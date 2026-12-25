"""IpcParser: KiCad 11+ IPC-API based equivalent of ecad/kicad.py's
PcbnewParser. Mirrors PcbnewParser method for method (see ecad/kicad.py)
so the two can be diffed side by side; the differences are almost entirely
in how each geometry/metadata value is fetched (kipy wrapper objects over
an IPC connection instead of SWIG pcbnew objects in-process).

Task split (see .superpowers/sdd/.../task-T2-brief.md and friends):
  T2 (this file's skeleton + the methods below not marked TODO): board
     bootstrap, metadata, board outline (edges), footprint_to_component,
     extra field data from the live board, latest_extra_data.
  T3: parse_shape (T2 implements this fully since parse_edges needs it),
      parse_text, parse_drawing, parse_drawings_on_layers, get_all_drawings.
  T4: parse_footprints.
  T5: parse_tracks, parse_zones.
"""

from __future__ import absolute_import

import math
import os
import re
from datetime import datetime

from kipy.board_types import (
    ArcTrack,
    Barcode,
    BoardArc,
    BoardBezier,
    BoardCircle,
    BoardLayer,
    BoardPolygon,
    BoardRectangle,
    BoardSegment,
    BoardText,
    BoardTextBox,
    Dimension,
    DrillShape,
    Field,
    PadStackShape,
    PadStackType,
    PadType,
    Track,
    Via,
    ViaType,
    Zone,
    ZoneType,
)
from kipy.common_types import (
    CompoundShape,
    Polygon as TextPolygonShape,
    Segment,
    Text,
    TextBox,
)
from kipy.geometry import PolygonWithHoles
from kipy.proto.board import board_commands_pb2
from kipy.proto.common.commands import base_commands_pb2

from .common import BoundingBox, Component, EcadParser, ExtraFieldData
from .kicad_extra import find_latest_schematic_data, parse_schematic_data
from .kicad_ipc_wire import (get_bezier_tracks, get_footprint_variants,
                             get_item_centerlines, get_item_outlines,
                             get_spline_tracks)
from .svgpath import create_path
from ..core.fontparser import FontParser

# Matches a KiCad text-variable token, e.g. "${REFERENCE}" -> group(1) is
# "REFERENCE". KiCad text variables never nest braces.
_TEXT_VAR_TOKEN_RE = re.compile(r'\$\{([^{}]*)\}')


class _UnknownFootprintItem(object):
    """Placeholder for a footprint child item kipy 0.8.0 has no type
    mapping for -- e.g. PCB_POINT ("Points()") and PCB_TABLE, both emitted
    by FOOTPRINT::SerializeDefinition (pcbnew/footprint.cpp:591-615) but
    absent from the 0.8.0 wheel's kipy.util.proto._any_urls map, so
    kipy.util.proto.unpack_any raises NotImplementedError for them.
    Exposes `.proto` (the original google.protobuf.Any) so
    Footprint._pack()/FootprintInstance.proto keep working when they walk
    every item's `.proto` to re-serialize it. Every accessor this parser
    (and kipy's own Footprint.pads/shapes/texts properties) uses filters
    items by isinstance() against a concrete Wrapper subclass, so these
    placeholders are silently invisible everywhere the parser looks."""

    def __init__(self, any_message):
        self.proto = any_message


def _install_tolerant_unwrap():
    """Monkeypatches kipy.board_types.unwrap so a footprint containing an
    item kipy 0.8.0 can't unwrap degrades to a placeholder instead of
    raising NotImplementedError out of Footprint.__init__ (which runs
    inside Board.get_footprints()/get_items() whenever a FootprintInstance
    is constructed) and aborting parsing for the entire board. Safe to call
    more than once -- idempotent via the `_ibom_tolerant` marker.

    This works because Footprint.__init__ looks up `unwrap` as a plain
    module-global name at call time (it's defined in the same module), so
    replacing the attribute on the module object is visible to existing
    code without needing to patch every caller."""
    import kipy.board_types as _kipy_board_types

    if getattr(_kipy_board_types.unwrap, '_ibom_tolerant', False):
        return

    _original_unwrap = _kipy_board_types.unwrap

    def _tolerant_unwrap(message):
        try:
            return _original_unwrap(message)
        except NotImplementedError:
            return _UnknownFootprintItem(message)

    _tolerant_unwrap._ibom_tolerant = True
    _kipy_board_types.unwrap = _tolerant_unwrap


class IpcParser(EcadParser):

    def __init__(self, file_name, config, logger, board):
        super(IpcParser, self).__init__(file_name, config, logger)
        self.board = board
        # Fetched once and cached so later parsing steps (T3/T4/T5) can
        # reuse these lists instead of round-tripping to KiCad per item.
        # Must happen after _install_tolerant_unwrap(): a footprint
        # carrying an item type kipy 0.8.0 doesn't know how to unwrap
        # (PCB_POINT/PCB_TABLE -- see #9 in the final review) would
        # otherwise raise out of Board.get_footprints() and fail the whole
        # board.
        # type: list[kipy.board_types.FootprintInstance]
        _install_tolerant_unwrap()
        self.footprints = list(board.get_footprints())
        # Also cached once: parse_edges() and get_all_drawings() both used
        # to call board.get_shapes() separately, costing an extra RPC for
        # no reason (final-review #19).
        self.shapes = list(board.get_shapes())
        self.font_parser = FontParser()
        self._variant_cache = {}
        # Populated once per parse by get_all_drawings() -> _prefetch_text_shapes(),
        # keyed by id(item) for the exact BoardText/BoardTextBox/Field/Dimension
        # wrapper instances stored in the drawings list it returns (T3).
        self._text_shape_cache = {}
        # Populated once per parse by get_all_drawings(): id(item) ->
        # owning FootprintInstance, for every footprint-owned drawing item
        # (ref/val/datasheet/description fields, other fields, and free
        # text/textboxes in the footprint definition). Used by
        # _prefetch_text_shapes to resolve ${REFERENCE}-style per-footprint
        # text variables and to fold "keep upright" rotation client-side,
        # since the IPC server's GetTextAsShapes has no footprint context.
        self._text_owner_footprint = {}
        # Populated once per parse_footprints() call (T4): pad.id.value ->
        # {BoardLayer: bool} from one batched CheckPadstackPresenceOnLayers
        # call, and (pad.id.value, BoardLayer) -> PolygonWithHoles from one
        # batched GetPadShapeAsPolygon call per layer. Also a scratch list
        # of (x_nm, y_nm) board-frame points used to compute each
        # footprint's local bbox as its pads/shapes are parsed.
        self._pad_presence_cache = {}
        self._pad_polygon_cache = {}
        self._current_bbox_points = []

    # -- variant helpers ---------------------------------------------------

    def _get_variants(self, footprint):
        # type: (...) -> dict
        """Cached wrapper around kicad_ipc_wire.get_footprint_variants."""
        key = footprint.id.value
        if key not in self._variant_cache:
            self._variant_cache[key] = get_footprint_variants(footprint)
        return self._variant_cache[key]

    def _get_variant_for_footprint(self, footprint):
        variant_name = self.config.kicad_variant
        if not variant_name:
            return None
        return self._get_variants(footprint).get(variant_name)

    # -- extra field data ----------------------------------------------

    def get_footprint_fields(self, footprint):
        # type: (...) -> dict
        props = {}
        reference = footprint.reference_field.text.value
        if reference:
            props['Reference'] = reference
        value = footprint.value_field.text.value
        if value:
            props['Value'] = value
        datasheet = footprint.datasheet_field.text.value
        if datasheet:
            props['Datasheet'] = datasheet
        for item in footprint.definition.items:
            if isinstance(item, Field):
                props[item.name] = item.text.value

        if footprint.attributes.do_not_populate:
            props['kicad_dnp'] = 'DNP'

        variant = self._get_variant_for_footprint(footprint)
        if variant:
            for k, v in variant.get('fields', {}).items():
                props[str(k)] = str(v)
            props['kicad_dnp'] = 'DNP' if variant.get('dnp') else ''

        return props

    def parse_extra_data_from_pcb(self):
        field_set = set()
        by_ref = {}
        by_index = {}

        for (i, f) in enumerate(self.footprints):
            props = self.get_footprint_fields(f)
            by_index[i] = props
            ref = f.reference_field.text.value
            ref_fields = by_ref.setdefault(ref, {})

            for k, v in props.items():
                field_set.add(k)
                ref_fields[k] = v

        return ExtraFieldData(list(field_set), by_ref, by_index)

    def get_extra_field_data(self, file_name):
        if os.path.abspath(file_name) == os.path.abspath(self.file_name):
            return self.parse_extra_data_from_pcb()
        if os.path.splitext(file_name)[1] == '.kicad_pcb':
            return None

        data = parse_schematic_data(file_name)
        if data is None:
            return None

        return ExtraFieldData(data[0], data[1])

    def latest_extra_data(self, extra_dirs=None):
        if extra_dirs is None:
            extra_dirs = []
        base_name = os.path.splitext(os.path.basename(self.file_name))[0]
        # Ruling: kipy 0.8.0 has no way to read the board's saved plot
        # settings/output directory (GetBoardPlotSettings doesn't exist in
        # the wheel) -- search only the board's own directory plus whatever
        # extra directories the caller passed in.
        file_dir_name = os.path.dirname(self.file_name)
        directories = [file_dir_name]
        for d in extra_dirs:
            if not os.path.isabs(d):
                d = os.path.join(file_dir_name, d)
            if os.path.exists(d):
                directories.append(d)
        return find_latest_schematic_data(base_name, directories)

    def extra_data_file_filter(self):
        return ('Netlist, xml and pcb files (*.net; *.xml; *.kicad_pcb)|'
                '*.net;*.xml;*.kicad_pcb')

    # -- geometry helpers ----------------------------------------------

    @staticmethod
    def normalize(point):
        # type: (...) -> list
        return [point.x * 1e-6, point.y * 1e-6]

    @staticmethod
    def normalize_angle(angle):
        # type: (...) -> float
        if isinstance(angle, (int, float)):
            return angle
        return angle.degrees

    @staticmethod
    def _arc_angles(start, mid, end, center):
        # type: (...) -> tuple
        """Computes (startangle, endangle) in degrees, in the exact
        convention legacy get_arc_angles (ecad/kicad.py:131-140) and
        render.js expect: render.js always draws
        ``ctx.arc(cx, cy, r, deg2rad(startangle), deg2rad(endangle))`` with
        no anticlockwise flag, which walks the angle in the increasing
        direction from startangle to endangle. kipy's
        ``start_angle()``/``end_angle()`` (geometry.py:749-775) are each
        independently normalized to [0, 2*pi) and don't encode which way
        the arc actually sweeps -- swapping them when end < start (as a
        naive port of the legacy code would) silently draws the arc's
        360-degree complement whenever the arc crosses the +X axis. This
        instead derives the sweep direction from where `mid` actually falls
        relative to `start`/`end`, exactly like KiCad's own EDA_SHAPE does
        it internally.
        """
        def ang(p):
            return math.degrees(math.atan2(p.y - center.y, p.x - center.x))

        a_s, a_m, a_e = ang(start), ang(mid), ang(end)
        sweep = (a_e - a_s) % 360.0
        if (a_m - a_s) % 360.0 <= sweep:
            a1, a2 = a_s, a_s + sweep
        else:
            a1, a2 = a_e, a_e + (a_s - a_e) % 360.0
        if a2 == a1:
            a2 += 360.0
        return round(a1, 2), round(a2, 2)

    @staticmethod
    def _tessellate_arc_node(node):
        # type: (...) -> list
        """Approximates a PolyLineNode arc segment (start/mid/end triplet)
        as a list of (x_nm, y_nm) points, since kipy does not pre-tessellate
        arcs embedded in polygon outlines/holes the way pcbnew's
        SHAPE_POLY_SET/SHAPE_LINE_CHAIN::CPoint() did.

        Uses the same client-side circle-fit math kipy itself uses for
        ArcStartMidEnd.center()/.radius() (documented in kipy as
        potentially differing slightly from KiCad's own geometry engine).
        """
        arc = node.arc
        start, mid, end = arc.start, arc.mid, arc.end
        center = arc.center()
        radius = arc.radius() if center is not None else 0
        if center is None or radius <= 0:
            # Degenerate arc (collinear points, etc.) -- fall back to the
            # three raw points rather than dropping the segment entirely.
            return [(start.x, start.y), (mid.x, mid.y), (end.x, end.y)]

        def _angle(p):
            return math.atan2(p.y - center.y, p.x - center.x)

        def _norm(a):
            two_pi = 2 * math.pi
            while a < 0:
                a += two_pi
            while a >= two_pi:
                a -= two_pi
            return a

        a_start = _angle(start)
        a_mid = _angle(mid)
        a_end = _angle(end)

        # Figure out which rotation direction (increasing or decreasing
        # angle) from start to end actually passes through mid, since the
        # three points alone don't tell us the sweep direction.
        ccw_delta = _norm(a_end - a_start)
        cw_delta = -_norm(a_start - a_end)
        mid_rel_ccw = _norm(a_mid - a_start)
        use_ccw = mid_rel_ccw <= abs(ccw_delta) + 1e-9

        delta = ccw_delta if use_ccw else cw_delta

        steps = max(2, min(64, int(abs(math.degrees(delta)) / 6) + 1))
        points = []
        for i in range(steps + 1):
            t = i / float(steps)
            a = a_start + delta * t
            points.append((center.x + radius * math.cos(a),
                           center.y + radius * math.sin(a)))
        return points

    def _polyline_to_points(self, polyline):
        # type: (...) -> list
        points = []
        for node in polyline:
            if node.has_point:
                p = node.point
                points.append([p.x * 1e-6, p.y * 1e-6])
            elif node.has_arc:
                for (x, y) in self._tessellate_arc_node(node):
                    points.append([x * 1e-6, y * 1e-6])
        return points

    # -- shape parsing (T2 implements this fully; T3 reuses/extends it) --

    def parse_shape(self, shape):
        # type: (...) -> dict | None
        """Parses a kipy board shape (BoardSegment/Arc/Circle/Rectangle/
        Polygon/Bezier, as returned by Board.get_shapes() or
        Footprint.shapes) into the drawing dict format described in
        DATAFORMAT.md. Mirrors PcbnewParser.parse_shape (ecad/kicad.py)."""
        stroke_width = shape.attributes.stroke.width * 1e-6
        filled = shape.attributes.fill.filled

        if isinstance(shape, BoardSegment):
            return {
                'type': 'segment',
                'start': self.normalize(shape.start),
                'end': self.normalize(shape.end),
                'width': stroke_width,
            }

        if isinstance(shape, BoardRectangle):
            tl = self.normalize(shape.top_left)
            br = self.normalize(shape.bottom_right)
            points = [
                tl,
                [br[0], tl[1]],
                br,
                [tl[0], br[1]],
            ]
            return {
                'type': 'polygon',
                'pos': [0, 0],
                'angle': 0,
                'polygons': [points],
                'width': stroke_width,
                'filled': 1 if filled else 0,
            }

        if isinstance(shape, BoardCircle):
            shape_dict = {
                'type': 'circle',
                'start': self.normalize(shape.center),
                'radius': shape.radius() * 1e-6,
                'width': stroke_width,
            }
            if filled:
                shape_dict['filled'] = 1
            return shape_dict

        if isinstance(shape, BoardArc):
            center = shape.center()
            radius = shape.radius() if center is not None else 0
            if center is None or radius <= 0:
                self.logger.info('Degenerate arc shape, skipping')
                return None
            a1, a2 = self._arc_angles(shape.start, shape.mid, shape.end,
                                      center)
            return {
                'type': 'arc',
                'start': self.normalize(center),
                'radius': radius * 1e-6,
                'startangle': a1,
                'endangle': a2,
                'width': stroke_width,
            }

        if isinstance(shape, BoardPolygon):
            polygons = []
            for poly in shape.polygons:
                polygons.append(self._polyline_to_points(poly.outline))
                for hole in poly.holes:
                    polygons.append(self._polyline_to_points(hole))
            shape_dict = {
                'type': 'polygon',
                'pos': [0, 0],
                'angle': 0,
                'polygons': polygons,
            }
            if not filled:
                shape_dict['filled'] = 0
                shape_dict['width'] = stroke_width
            return shape_dict

        if isinstance(shape, BoardBezier):
            return {
                'type': 'curve',
                'start': self.normalize(shape.start),
                'cpa': self.normalize(shape.control1),
                'cpb': self.normalize(shape.control2),
                'end': self.normalize(shape.end),
                'width': stroke_width,
            }

        self.logger.info('Unsupported shape %s, skipping',
                         type(shape).__name__)
        return None

    @staticmethod
    def _add_shape_to_bbox(shape_dict, bbox):
        # type: (dict, BoundingBox) -> None
        """Extends the ecad.common.BoundingBox helper with support for the
        'curve' (bezier) drawing type, which it doesn't handle -- used
        instead of EcadParser.add_drawing_bounding_box for edges since we
        compute the outline bbox from parsed shape points rather than an
        extra get_item_bounding_box() round trip."""
        t = shape_dict.get('type')
        width = shape_dict.get('width', 0) or 0
        if t == 'segment' or t == 'rect':
            s, e = shape_dict['start'], shape_dict['end']
            bbox.add_segment(s[0], s[1], e[0], e[1], width / 2)
        elif t == 'circle':
            s = shape_dict['start']
            bbox.add_circle(s[0], s[1], shape_dict.get('radius', 0) + width / 2)
        elif t == 'arc':
            # Conservative: bound by the full circle the arc lies on rather
            # than computing the exact arc extent.
            s = shape_dict['start']
            bbox.add_circle(s[0], s[1], shape_dict.get('radius', 0) + width / 2)
        elif t == 'polygon':
            for polygon in shape_dict.get('polygons', []):
                for point in polygon:
                    bbox.add_point(point[0], point[1])
        elif t == 'curve':
            for key in ('start', 'cpa', 'cpb', 'end'):
                p = shape_dict[key]
                bbox.add_point(p[0], p[1])

    def parse_edges(self):
        # type: () -> tuple
        edges = []
        bbox = BoundingBox()

        shapes = list(self.shapes)
        for f in self.footprints:
            shapes.extend(f.definition.shapes)

        for shape in shapes:
            if shape.layer != BoardLayer.BL_Edge_Cuts:
                continue
            parsed = self.parse_shape(shape)
            if parsed is None:
                continue
            edges.append(parsed)
            self._add_shape_to_bbox(parsed, bbox)

        if not bbox.initialized():
            return edges, None
        return edges, bbox.to_dict()

    # -- text/drawing parsing (T3) ---------------------------------------

    def _get_text_as_shapes(self, texts):
        # type: (list) -> list
        """Batched equivalent of KiCad.get_text_as_shapes() (kipy/kicad.py),
        reimplemented directly against Board.client since IpcParser only
        holds a Board (not a KiCad connection object). This is safe: the
        underlying RPC (GetTextAsShapes) is a stateless utility command that
        operates on generic Text/TextBox value objects and needs no document
        context -- KiCad.get_text_as_shapes does exactly the same
        `self._client.send(cmd, ...)` call kipy/kicad.py:241-259, just from
        an object this parser doesn't keep a reference to."""
        if not texts:
            return []
        cmd = base_commands_pb2.GetTextAsShapes()
        for t in texts:
            inner = base_commands_pb2.TextOrTextBox()
            if isinstance(t, TextBox):
                inner.textbox.CopyFrom(t.proto)
            else:
                inner.text.CopyFrom(t.proto)
            cmd.text.append(inner)
        reply = self.board.client.send(cmd, base_commands_pb2.GetTextAsShapesResponse)
        return [CompoundShape(entry.shapes) for entry in reply.text_with_shapes]

    @staticmethod
    def _text_value_and_thickness(item):
        # type: (...) -> tuple
        """Returns (Text-or-TextBox value object, stroke width in nm) for a
        drawing item that has shape-renderable text, or (None, 0) for one
        that doesn't.

        BoardTextBox is intentionally excluded: for TextOrTextBox.textbox,
        the server copies only the text and attributes into a dummy Text
        and never sets a position (api_handler_common.cpp:397-402), so
        GetTextAsShapes would draw the text at the board origin instead of
        inside the box (final-review #8). Reproducing the box's real anchor
        client-side needs the same maths as PCB_TEXTBOX::GetDrawPos
        (margins, justification, rotation) with no live KiCad available to
        verify it against, so per the review's "simpler alternative" this
        skips text-box text entirely rather than risk drawing it in a
        different wrong place; see parse_text's BoardTextBox branch."""
        if isinstance(item, Field):
            board_text = item.text
            return board_text.as_text(), board_text.attributes.stroke_width
        if isinstance(item, BoardText):
            return item.as_text(), item.attributes.stroke_width
        if isinstance(item, BoardTextBox):
            return None, 0
        if isinstance(item, Dimension):
            return item.text, item.text.attributes.stroke_width
        return None, 0

    def _compound_shape_to_drawing(self, compound, thickness):
        # type: (CompoundShape, float) -> dict
        """Converts a CompoundShape (kipy.common_types, as returned by
        KiCad.get_text_as_shapes()) into the drawing dict format described
        in DATAFORMAT.md, mirroring the GetEffectiveTextShape branch of
        PcbnewParser.parse_text (kicad.py:309-332). Outline/TrueType-style
        fonts return filled Polygon subshapes (possibly with holes); stroke
        fonts return Segment subshapes -- never both for the same text, and
        legacy prefers the segment/svgpath form whenever any segments are
        present, so this does the same."""
        segments = []
        polygons = []
        for shape in compound.shapes:
            if isinstance(shape, Segment):
                segments.append(
                    [self.normalize(shape.start), self.normalize(shape.end)])
            elif isinstance(shape, TextPolygonShape):
                for poly in shape.polygons:
                    polygons.append(self._polyline_to_points(poly.outline))
                    for hole in poly.holes:
                        polygons.append(self._polyline_to_points(hole))
            else:
                self.logger.info('Unsupported subshape in text: %s',
                                 type(shape).__name__)
        if segments:
            return {
                'thickness': thickness,
                'svgpath': create_path(segments)
            }
        return {'polygons': polygons}

    @staticmethod
    def _copy_text_value(value):
        # type: (...) -> object
        """Returns an independent copy of a Text/TextBox value object, so it
        can be mutated (variable expansion, keep-upright angle folding)
        without touching whatever item it was read from."""
        if isinstance(value, TextBox):
            return TextBox(proto=value.proto)
        return Text(proto=value.proto)

    @staticmethod
    def _fold_keep_upright_angle(angle_degrees):
        # type: (float) -> float
        """Client-side equivalent of PCB_TEXT::GetDrawRotation's
        keep-upright folding (pcbnew/pcb_text.cpp:220-239): keeps the angle
        in ]-90, 90] degrees so upright text on a 180-degree-rotated
        footprint doesn't render upside down. The IPC server's
        GetTextAsShapes renders a plain EDA_TEXT with the raw stored angle
        and has no knowledge of keep-upright (see final-review #7)."""
        while angle_degrees > 90.0:
            angle_degrees -= 180.0
        while angle_degrees <= -90.0:
            angle_degrees += 180.0
        return angle_degrees

    def _footprint_scoped_var_value(self, name, footprint):
        # type: (str, ...) -> str | None
        """Client-side equivalent of the footprint-scoped branches of
        FOOTPRINT::ResolveTextVar (pcbnew/footprint.cpp:1479-1583) that the
        IPC server's GetShownText/GetTextAsShapes can't resolve, since it
        builds a bare EDA_TEXT with no footprint context
        (common/api/api_handler_common.cpp:392-416). Returns None for any
        token this doesn't recognize, so the caller can leave it untouched
        for the board-level expand_text_variables() batch (or leave it
        unexpanded, matching ExpandTextVars' own behaviour for unknown
        tokens)."""
        if name == 'REFERENCE':
            return footprint.reference_field.text.value
        if name == 'VALUE':
            return footprint.value_field.text.value
        if name == 'FOOTPRINT_NAME':
            return footprint.definition.id.name
        if name == 'FOOTPRINT_LIBRARY':
            return footprint.definition.id.library
        if name == 'LAYER':
            return {
                BoardLayer.BL_F_Cu: 'F.Cu',
                BoardLayer.BL_B_Cu: 'B.Cu',
            }.get(footprint.layer, '')
        for item in footprint.definition.items:
            if isinstance(item, Field) and item.name == name:
                return item.text.value
        return None

    def _expand_footprint_vars(self, text_value, footprint):
        # type: (str, ...) -> str
        """Substitutes ${REFERENCE}/${VALUE}/${FOOTPRINT_NAME}/
        ${FOOTPRINT_LIBRARY}/${LAYER}/${<field name>} tokens in `text_value`
        using `footprint`'s own data. Any other token (${REVISION},
        ${CURRENT_DATE}, project variables, ...) is left as-is so it can
        still be resolved by the batched board.expand_text_variables()
        call in _prefetch_text_shapes."""
        def repl(match):
            value = self._footprint_scoped_var_value(match.group(1),
                                                      footprint)
            return match.group(0) if value is None else value

        return _TEXT_VAR_TOKEN_RE.sub(repl, text_value)

    def _prefetch_text_shapes(self, drawings):
        # type: (list) -> None
        """Populates self._text_shape_cache (keyed by id(item), for the
        exact wrapper instances in `drawings`) with one batched
        GetTextAsShapes call covering every text-renderable item (board
        text/textboxes, visible footprint fields, dimension text) --
        instead of one RPC per item. Barcodes are not text objects and are
        never included here (see parse_barcode).

        Before batching, this also (final-review #6/#7):
          - substitutes footprint-scoped text variables (${REFERENCE}, ...)
            client-side for footprint-owned items (self._text_owner_footprint,
            populated by get_all_drawings), since the server-side
            GetTextAsShapes has no footprint context to resolve them with;
          - folds "keep upright" rotation into ]-90, 90] degrees for
            footprint-owned Field/BoardText items that have it set, since
            the server renders the raw stored angle;
          - sends every remaining string that still contains '${' (board
            title-block/project variables, or a footprint-scoped token this
            parser doesn't recognize) through one batched
            board.expand_text_variables() call.
        Each substitution is applied to a private copy of the item's
        Text/TextBox value (_copy_text_value) so the original wrapper
        objects are never mutated."""
        entries = []  # type: list[list]  # [key, value] pairs, value mutable
        thickness_by_key = {}
        for _, item in drawings:
            if isinstance(item, Field) and not item.visible:
                continue
            value, stroke_width = self._text_value_and_thickness(item)
            if value is None:
                continue
            text_value = value.value
            if not text_value:
                continue

            footprint = self._text_owner_footprint.get(id(item))
            new_text = text_value
            if '${' in text_value and footprint is not None:
                new_text = self._expand_footprint_vars(text_value, footprint)

            new_angle = None
            if (footprint is not None and
                    isinstance(item, (Field, BoardText)) and
                    value.attributes.keep_upright):
                folded = self._fold_keep_upright_angle(value.attributes.angle)
                if folded != value.attributes.angle:
                    new_angle = folded

            if new_text != text_value or new_angle is not None:
                value = self._copy_text_value(value)
                value.value = new_text
                if new_angle is not None:
                    value.attributes.angle = new_angle

            key = id(item)
            entries.append([key, value])
            thickness_by_key[key] = stroke_width * 1e-6

        if not entries:
            return

        # Batch-expand any strings still containing '${' (board title
        # block / project variables -- the server resolves these via
        # BOARD::ResolveTextVar, api_handler_board.cpp:1201-1231) in one
        # RPC, same as the title-block expansion in parse().
        expand_indices = [i for i, (_, v) in enumerate(entries)
                          if '${' in v.value]
        if expand_indices:
            try:
                texts = [entries[i][1].value for i in expand_indices]
                expanded = self.board.expand_text_variables(texts)
                for i, new_text in zip(expand_indices, expanded):
                    key, value = entries[i]
                    if new_text != value.value:
                        value = self._copy_text_value(value)
                        value.value = new_text
                        entries[i][1] = value
            except Exception as e:
                self.logger.info(
                    'Failed to expand board/project text variables: %s'
                    % (e,))

        keys = [key for key, _ in entries]
        values = [value for _, value in entries]

        try:
            shapes = self._get_text_as_shapes(values)
        except Exception as e:
            self.logger.warn(
                'Failed to fetch text shapes from KiCad: %s' % (e,))
            return

        if len(shapes) != len(keys):
            self.logger.warn(
                'get_text_as_shapes returned %d results for %d requested '
                'text items, results may be misaligned'
                % (len(shapes), len(keys)))

        for key, compound in zip(keys, shapes):
            self._text_shape_cache[key] = self._compound_shape_to_drawing(
                compound, thickness_by_key[key])

    def parse_text(self, text):
        # type: (...) -> dict | None
        """Mirrors PcbnewParser.parse_text (ecad/kicad.py), but always takes
        the GetEffectiveTextShape-equivalent branch (kicad.py:309-332) since
        kipy always has get_text_as_shapes -- there is no SWIG-era fallback
        to a client-rendered newstroke-font text dict, so font_data stays
        unused for board/footprint text here just as it does for modern
        (post-KiCad-6) legacy runs."""
        if isinstance(text, Field):
            if not text.visible:
                return None
            value = text.text.value
            knockout = False
        elif isinstance(text, BoardText):
            value = text.value
            knockout = bool(text.proto.knockout)
        elif isinstance(text, BoardTextBox):
            # final-review #8: for TextOrTextBox.textbox the server copies
            # only the text and attributes into a dummy Text and never sets
            # a position (api_handler_common.cpp:397-402), so
            # GetTextAsShapes would draw this at the board origin instead
            # of inside the box. Reproducing the box's real anchor needs
            # PCB_TEXTBOX::GetDrawPos's margin/justification/rotation maths
            # with no live KiCad available to verify it against, so -- per
            # the review's own "simpler alternative" -- skip the text
            # rather than draw it in a different wrong place.
            # _text_value_and_thickness already excludes BoardTextBox from
            # the GetTextAsShapes batch, so there is never a cache entry to
            # fall through to here.
            if text.value:
                self.logger.info(
                    'Text box %r skipped: no text-anchor equivalent of '
                    'PCB_TEXTBOX::GetDrawPos available via the IPC API in '
                    'kicad-python 0.8.0' % (text.value,))
            return None
        else:
            self.logger.info('Unsupported text item %s, skipping',
                             type(text).__name__)
            return None

        if not value:
            return None

        if knockout:
            # kipy has no equivalent of pcbnew's IsKnockout()/
            # GetEffectiveShape() combination (kicad.py:282-292) which
            # returns the full inverted background polygon for knockout
            # text; get_text_as_shapes only ever sees the plain
            # kipy.common_types.Text value (no knockout flag on that type),
            # so it can only reproduce the glyph shapes, not the knocked-out
            # background box.
            self.logger.info(
                'Knockout text %r rendered as plain glyph shapes: no '
                'GetEffectiveShape equivalent for knockout text in '
                'kicad-python 0.8.0', value)

        cached = self._text_shape_cache.get(id(text))
        if cached is None:
            self.logger.info(
                'No text-as-shapes result for %r, skipping', value)
            return None
        return cached

    def parse_dimension(self, d):
        # type: (Dimension) -> dict | None
        """Mirrors PcbnewParser.parse_dimension (kicad.py:371-393), but only
        renders the dimension's text -- kipy's Dimension has no equivalent
        of pcbnew's GetShapes() (extension lines/arrows/witness lines), and
        the proto source's own comment on Dimension (board_types.proto:1167)
        only promises GetTextAsShapes covers the *text's* visual appearance,
        not the full dimension geometry."""
        self.logger.info(
            'Dimension extension lines/arrows are not available via the '
            'IPC API in kicad-python 0.8.0 (no GetShapes() equivalent for '
            'Dimension items); only the dimension text is rendered.')
        cached = self._text_shape_cache.get(id(d))
        if cached is None:
            self.logger.info('No text-as-shapes result for dimension, '
                             'skipping')
            return None
        return cached

    def parse_barcode(self, d):
        # type: (Barcode) -> dict | None
        """Mirrors PcbnewParser.parse_barcode (kicad.py:395-408), but always
        skips: kipy's Barcode (unlike pcbnew's BARCODE/PCB_BARCODE) exposes
        no GetPolyShape()/polygon-outline equivalent, and it isn't a
        Text/TextBox so it can't go through get_text_as_shapes either."""
        self.logger.warn(
            'Barcode item with text %r skipped: no polygon or shape '
            'accessor for Barcode in kicad-python 0.8.0' % (d.text,))
        return None

    def parse_drawing(self, d):
        # type: (...) -> list
        """Mirrors PcbnewParser.parse_drawing (kicad.py:410-432)."""
        result = []
        if isinstance(d, (BoardSegment, BoardArc, BoardCircle,
                          BoardRectangle, BoardPolygon, BoardBezier)):
            s = self.parse_shape(d)
        elif isinstance(d, (BoardText, BoardTextBox, Field)):
            s = self.parse_text(d)
        elif isinstance(d, Dimension):
            s = self.parse_dimension(d)
        elif isinstance(d, Barcode):
            s = self.parse_barcode(d)
        else:
            self.logger.info('Unsupported drawing type %s, skipping',
                             type(d).__name__)
            s = None
        if s:
            result.append(s)
        return result

    def parse_drawings_on_layers(self, drawings, f_layer, b_layer):
        # type: (list, ...) -> dict
        """Mirrors PcbnewParser.parse_drawings_on_layers (kicad.py:453-471)."""
        front = []
        back = []

        for kind, item in drawings:
            layer = item.layer
            if layer not in (f_layer, b_layer):
                continue
            for drawing in self.parse_drawing(item):
                if kind in ('ref', 'val'):
                    drawing[kind] = 1
                if layer == f_layer:
                    front.append(drawing)
                else:
                    back.append(drawing)

        return {
            'F': front,
            'B': back
        }

    def get_all_drawings(self):
        # type: () -> list
        """Mirrors PcbnewParser.get_all_drawings (kicad.py:473-487).

        Board-level get_shapes()/get_text() also return footprint-owned
        shapes/text flattened in with everything else (their `.parent` is
        the footprint's KIID) -- see the cheat-sheet's "two views of the
        same state, not additive" gotcha. To avoid double-drawing those,
        items whose `.parent` is one of self.footprints' ids are excluded
        from the board-level pass and picked up instead via
        `footprint.definition.shapes`/`.texts` below (items parented to a
        Group rather than a footprint are correctly kept in the board-level
        pass, since their `.parent` is the group's id, not a footprint id).
        Dimensions and barcodes are never footprint children, so no such
        filtering applies to them.
        """
        footprint_ids = set(f.id.value for f in self.footprints)

        def owned_by_footprint(item):
            parent = item.parent
            return parent is not None and parent.value in footprint_ids

        drawings = []

        for shape in self.shapes:
            if not owned_by_footprint(shape):
                drawings.append((type(shape).__name__, shape))

        for text in self.board.get_text():
            if not owned_by_footprint(text):
                drawings.append((type(text).__name__, text))

        for dim in self.board.get_dimensions():
            drawings.append(('Dimension', dim))

        for barcode in self.board.get_barcodes():
            drawings.append(('Barcode', barcode))

        self._text_owner_footprint = {}
        for f in self.footprints:
            for kind, field in (('ref', f.reference_field),
                               ('val', f.value_field),
                               ('Field', f.datasheet_field),
                               ('Field', f.description_field)):
                drawings.append((kind, field))
                self._text_owner_footprint[id(field)] = f
            for shape in f.definition.shapes:
                drawings.append((type(shape).__name__, shape))
            for item in f.definition.texts:
                drawings.append((type(item).__name__, item))
                self._text_owner_footprint[id(item)] = f

        self._prefetch_text_shapes(drawings)

        return drawings

    # -- footprint/pad parsing (T4) ---------------------------------------

    # Trapezoid and chamfered-rect are reported as "custom" (with an actual
    # KiCad-tessellated polygon fetched via GetPadShapeAsPolygon), rather
    # than reimplementing pcbnew's local trapezoid-corner/chamfer-ratio math
    # client side -- ruling: "to keep it simple". Rendering is identical
    # either way (render.js draws any "custom" pad from its polygon
    # points); the only difference from legacy is the pad dict's "shape"
    # tag and the absence of "chamfpos"/"chamfratio" for chamfered pads.
    _PAD_SHAPE_LOOKUP = {
        PadStackShape.PSS_RECTANGLE: 'rect',
        PadStackShape.PSS_OVAL: 'oval',
        PadStackShape.PSS_CIRCLE: 'circle',
        PadStackShape.PSS_ROUNDRECT: 'roundrect',
        PadStackShape.PSS_TRAPEZOID: 'custom',
        PadStackShape.PSS_CHAMFEREDRECT: 'custom',
        PadStackShape.PSS_CUSTOM: 'custom',
    }
    _CUSTOM_POLYGON_SHAPES = (
        PadStackShape.PSS_CUSTOM,
        PadStackShape.PSS_TRAPEZOID,
        PadStackShape.PSS_CHAMFEREDRECT,
    )
    _DRILL_SHAPE_LOOKUP = {
        DrillShape.DS_CIRCLE: 'circle',
        DrillShape.DS_OBLONG: 'oblong',
    }

    @staticmethod
    def _pad_is_through_hole(pad):
        # type: (...) -> bool
        """Mirrors PcbnewParser._pad_is_through_hole (kicad.py:489-498)."""
        return pad.pad_type in (PadType.PT_PTH, PadType.PT_NPTH)

    @staticmethod
    def _rotate_xy(x, y, angle_degrees):
        # type: (float, float, float) -> tuple
        """Rotates (x, y) about the origin by angle_degrees, using the same
        clockwise-positive, Y-down convention as
        kipy.geometry.Vector2.rotate() (relative-coordinate form:
        pt' = center + Rotate(pt - center, angle)); verified numerically
        against a real Vector2.rotate() call in the T4 smoke test.

        Used both "forward" (place a local, unrotated point at an item's
        own rotation -- pass +angle_degrees) and "inverse" (bring an
        absolute/board-frame point back into an item's local, unrotated
        frame -- pass -angle_degrees)."""
        if not angle_degrees:
            return x, y
        theta = math.radians(angle_degrees)
        sin_a = math.sin(theta)
        cos_a = math.cos(theta)
        return y * sin_a + x * cos_a, y * cos_a - x * sin_a

    def _get_padstack_layer(self, padstack, layer):
        # type: (...) -> object | None
        """Picks the PadStackLayer entry describing a pad's shape/size/etc.
        on `layer`. PST_NORMAL padstacks share one entry for every copper
        layer (ruling: "for PST_NORMAL use the single copper layer entry");
        front/inner/back and custom stacks have one entry per copper layer,
        so pick the one for the requested outer layer, falling back to the
        first available entry if that specific layer has none."""
        if padstack.type == PadStackType.PST_NORMAL:
            layers = padstack.copper_layers
            return layers[0] if layers else None
        entry = padstack.copper_layer(layer)
        if entry is not None:
            return entry
        layers = padstack.copper_layers
        return layers[0] if layers else None

    def _pad_entries(self, pad):
        # type: (...) -> list
        """Determines the output pad-dict entries for `pad`: a list of
        (layer_letters, kicad_layer, ps_layer) tuples. Replaces legacy's
        FlashLayer()/custom_padstack special-casing (kicad.py:500-536)
        entirely with the batched CheckPadstackPresenceOnLayers result
        (self._pad_presence_cache, populated once per parse_footprints()
        call), per the ruling:
          - PST_NORMAL padstacks share one geometry entry (from
            copper_layers, canonically the F_Cu entry) covering whichever
            of F/B are actually present -- one merged pad dict, "layers"
            lists whatever is present (may be both, one, or -- for an
            unflashed NPTH -- neither, provided the pad is still
            through-hole).
          - Front/inner/back or custom padstacks get one independent entry
            per present outer layer, each with its own geometry -- mirrors
            legacy's per-layer FlashLayer() branch, but driven by the
            batched presence check instead of a live per-pad RPC.
        Returns [] if the pad has no copper presence on either outer layer
        and isn't through-hole (nothing to draw)."""
        presence = self._pad_presence_cache.get(pad.id.value, {})
        front = presence.get(BoardLayer.BL_F_Cu, False)
        back = presence.get(BoardLayer.BL_B_Cu, False)
        is_th = self._pad_is_through_hole(pad)
        if not front and not back and not is_th:
            return []

        padstack = pad.padstack
        if padstack.type == PadStackType.PST_NORMAL:
            letters = (['F'] if front else []) + (['B'] if back else [])
            ps_layer = self._get_padstack_layer(padstack, BoardLayer.BL_F_Cu)
            return [(letters, BoardLayer.BL_F_Cu, ps_layer)]

        entries = []
        for layer, letter, present in (
                (BoardLayer.BL_F_Cu, 'F', front),
                (BoardLayer.BL_B_Cu, 'B', back)):
            if present:
                ps_layer = self._get_padstack_layer(padstack, layer)
                entries.append(([letter], layer, ps_layer))
        return entries

    def _prefetch_pad_presence(self, pads):
        # type: (list) -> dict
        """One batched CheckPadstackPresenceOnLayers call for every pad on
        the board (F_Cu + B_Cu), replacing per-pad FlashLayer() calls.
        Returns {pad.id.value: {BoardLayer: bool}}. Falls back to static
        padstack.layers membership (no flashing-awareness) if the RPC
        itself fails, per the "log once and degrade, never raise" ruling."""
        presence_by_id = {}
        if not pads:
            return presence_by_id
        try:
            raw = self.board.check_padstack_presence_on_layers(
                pads, [BoardLayer.BL_F_Cu, BoardLayer.BL_B_Cu])
        except Exception as e:
            self.logger.info(
                'CheckPadstackPresenceOnLayers failed (%s); falling back '
                'to static padstack layer-set membership for pad F/B '
                'presence', e)
            for pad in pads:
                layers = set(pad.padstack.layers)
                presence_by_id[pad.id.value] = {
                    BoardLayer.BL_F_Cu: BoardLayer.BL_F_Cu in layers,
                    BoardLayer.BL_B_Cu: BoardLayer.BL_B_Cu in layers,
                }
            return presence_by_id

        for pad, layers in raw.items():
            presence_by_id[pad.id.value] = layers
        return presence_by_id

    def _fetch_pad_polygons(self, pads, layer):
        # type: (list, ...) -> dict
        """One batched GetPadShapeAsPolygon call for `pads` on `layer`.
        Returns {pad.id.value: PolygonWithHoles}. Calls the raw command
        directly rather than Board.get_pad_shapes_as_polygons(), since that
        wrapper's list overload silently drops any pad with no result
        instead of reporting which pad went missing (kipy/board.py: builds
        the result via `[... for p in (...) if p is not None]`, discarding
        which pad each None belonged to) -- the id-keyed dict built here
        instead lets parse_pad_layer() tell "no polygon for this pad" apart
        cleanly and degrade that one pad only, never misaligning pad<->
        polygon pairs if some pads in the batch have no result."""
        if not pads:
            return {}
        cmd = board_commands_pb2.GetPadShapeAsPolygon()
        cmd.board.CopyFrom(self.board.document)
        cmd.layer = layer
        for pad in pads:
            cmd.pads.append(pad.id)
        try:
            reply = self.board.client.send(
                cmd, board_commands_pb2.PadShapeAsPolygonResponse)
        except Exception as e:
            self.logger.info(
                'GetPadShapeAsPolygon failed for layer %s (%s); custom-'
                'shaped pads on that layer will be skipped', layer, e)
            return {}
        return {
            kiid.value: PolygonWithHoles(poly)
            for kiid, poly in zip(reply.pads, reply.polygons)
        }

    def _polyline_nm_points(self, polyline):
        # type: (...) -> list
        """Raw-nanometer counterpart of _polyline_to_points (T2): same node
        walk (including arc tessellation via _tessellate_arc_node), but
        returns (x_nm, y_nm) tuples instead of scaled-and-normalized
        [x_mm, y_mm] pairs, since pad polygon points need a rotation
        transform applied (in nm, for precision) before they're scaled."""
        points = []
        for node in polyline:
            if node.has_point:
                p = node.point
                points.append((p.x, p.y))
            elif node.has_arc:
                for (x, y) in self._tessellate_arc_node(node):
                    points.append((x, y))
        return points

    def _polygon_to_pad_local_points(self, polygon, pos, angle_degrees,
                                     offset):
        # type: (...) -> list
        """Converts a PolygonWithHoles in board-frame (absolute) nm
        coordinates -- as returned by GetPadShapeAsPolygon -- into the
        pad-relative, unrotated-frame point lists iBOM's pad dict expects
        (matching what pcbnew's MergePrimitivesAsPolygon gave legacy at
        kicad.py:574-583: local coordinates, no pad position, rotation or
        anchor offset baked in, since render.js's drawPad() applies
        ctx.translate(pad.pos) + ctx.rotate(-pad.angle) +
        ctx.translate(pad.offset) itself before drawing
        pad.polygons/pad.path2d).

        For every point: subtract the pad's absolute position, rotate by
        -angle_degrees about the origin (undoing the placement rotation
        GetPadShapeAsPolygon already baked into its board-frame result),
        then subtract the padstack layer's anchor offset -- GetPadShapeAsPolygon
        returns the shape at ShapePos(), i.e. with that offset already
        included (api_handler_board.cpp:1116-1120, pad.cpp:3043), so leaving
        it in here would have render.js's ctx.translate(pad.offset) apply it
        a second time (final-review #11). See _rotate_xy for the rotation
        convention."""
        polygons = []
        for line in [polygon.outline] + list(polygon.holes):
            points = []
            for (x, y) in self._polyline_nm_points(line):
                rx, ry = self._rotate_xy(x - pos.x, y - pos.y,
                                         -angle_degrees)
                points.append([(rx - offset.x) * 1e-6,
                              (ry - offset.y) * 1e-6])
            polygons.append(points)
        return polygons

    def _pad_simple_shape_bbox_points_nm(self, pos, angle_degrees, size,
                                          offset):
        # type: (...) -> list
        """Board-frame (absolute) nm corner points of a rect/oval/
        roundrect/circle pad's bounding box on one layer -- a conservative
        sample (not exact for circles/rounded corners) used only for the
        footprint bbox, never for rendering. The 4 corners of the pad's own
        local size box (offset by the padstack layer's anchor offset) are
        placed at the pad's own absolute position/rotation."""
        hw, hh = size.x / 2.0, size.y / 2.0
        ox, oy = offset.x, offset.y
        points = []
        for (lx, ly) in ((ox - hw, oy - hh), (ox + hw, oy - hh),
                        (ox + hw, oy + hh), (ox - hw, oy + hh)):
            rx, ry = self._rotate_xy(lx, ly, angle_degrees)
            points.append((pos.x + rx, pos.y + ry))
        return points

    def _shape_bbox_points_nm(self, shape):
        # type: (...) -> list
        """Board-frame (absolute) nm sample points bounding a footprint
        graphic shape (BoardSegment/Rectangle/Circle/Arc/Polygon/Bezier),
        for the footprint bbox only -- conservative for curved shapes
        (mirrors _add_shape_to_bbox's "bound arcs by their full circle"
        trade-off from T2/T3), never used for rendering."""
        if isinstance(shape, BoardSegment):
            return [(shape.start.x, shape.start.y),
                    (shape.end.x, shape.end.y)]
        if isinstance(shape, BoardRectangle):
            tl, br = shape.top_left, shape.bottom_right
            return [(tl.x, tl.y), (br.x, tl.y), (br.x, br.y), (tl.x, br.y)]
        if isinstance(shape, BoardCircle):
            c = shape.center
            r = shape.radius()
            return [(c.x - r, c.y - r), (c.x + r, c.y - r),
                    (c.x + r, c.y + r), (c.x - r, c.y + r)]
        if isinstance(shape, BoardArc):
            center = shape.center()
            radius = shape.radius() if center is not None else 0
            if center is None or radius <= 0:
                return [(shape.start.x, shape.start.y),
                        (shape.mid.x, shape.mid.y),
                        (shape.end.x, shape.end.y)]
            return [(center.x - radius, center.y - radius),
                    (center.x + radius, center.y - radius),
                    (center.x + radius, center.y + radius),
                    (center.x - radius, center.y + radius)]
        if isinstance(shape, BoardPolygon):
            points = []
            for poly in shape.polygons:
                points.extend(self._polyline_nm_points(poly.outline))
                for hole in poly.holes:
                    points.extend(self._polyline_nm_points(hole))
            return points
        if isinstance(shape, BoardBezier):
            return [(shape.start.x, shape.start.y),
                    (shape.control1.x, shape.control1.y),
                    (shape.control2.x, shape.control2.y),
                    (shape.end.x, shape.end.y)]
        return []

    def _footprint_bbox(self, fp_pos, fp_angle, points):
        # type: (...) -> dict
        """Computes the footprint bbox dict exactly as kicad.py:655-661
        (pos/relpos/size/angle), without any extra RPC: rotates every given
        board-frame point by -fp_angle about fp_pos (bringing it into the
        footprint's own local, zero-rotation frame -- equivalent to
        legacy's "copy the footprint, zero its position and orientation,
        ask pcbnew for its rect" trick, kicad.py:636-654) and takes
        min/max."""
        min_x = min_y = max_x = max_y = None
        for (x, y) in points:
            lx, ly = self._rotate_xy(x - fp_pos.x, y - fp_pos.y, -fp_angle)
            lx *= 1e-6
            ly *= 1e-6
            if min_x is None:
                min_x = max_x = lx
                min_y = max_y = ly
            else:
                if lx < min_x:
                    min_x = lx
                if lx > max_x:
                    max_x = lx
                if ly < min_y:
                    min_y = ly
                if ly > max_y:
                    max_y = ly
        pos = self.normalize(fp_pos)
        if min_x is None:
            return {'pos': pos, 'relpos': [0, 0], 'size': [0, 0],
                    'angle': fp_angle}
        return {
            'pos': pos,
            'relpos': [min_x, min_y],
            'size': [max_x - min_x, max_y - min_y],
            'angle': fp_angle,
        }

    def parse_pad_layer(self, pad, layer):
        # type: (...) -> dict | None
        """Mirrors PcbnewParser.parse_pad_layer (kicad.py:538-627). Also
        accumulates this pad-layer's bbox contribution into
        self._current_bbox_points (reset per footprint by
        parse_footprints) as a side effect, to avoid a second pass
        recomputing ps_layer/polygon lookups just for the bbox."""
        padstack = pad.padstack
        ps_layer = self._get_padstack_layer(padstack, layer)
        if ps_layer is None:
            self.logger.info(
                'Pad %s has no padstack layer entry for layer %s, '
                'skipping', pad.number, layer)
            return None

        shape = self._PAD_SHAPE_LOOKUP.get(ps_layer.shape, '')
        if shape == '':
            self.logger.info('Unsupported pad shape %s, skipping.',
                             ps_layer.shape)
            return None

        pos = pad.position
        angle = padstack.angle.degrees
        size_nm = ps_layer.size

        pad_dict = {
            'pos': self.normalize(pos),
            'size': self.normalize(size_nm),
            'angle': angle,
            'shape': shape,
        }

        if shape == 'custom':
            polygon = self._pad_polygon_cache.get((pad.id.value, layer))
            if polygon is None:
                self.logger.info(
                    'No polygon geometry available from KiCad for custom-'
                    'shaped pad %s on layer %s, skipping', pad.number,
                    layer)
                return None
            pad_dict['polygons'] = self._polygon_to_pad_local_points(
                polygon, pos, angle, ps_layer.offset)
            self._current_bbox_points.extend(
                self._polyline_nm_points(polygon.outline))
            for hole in polygon.holes:
                self._current_bbox_points.extend(
                    self._polyline_nm_points(hole))
        else:
            if shape == 'roundrect':
                pad_dict['radius'] = (ps_layer.corner_rounding_ratio *
                                      min(pad_dict['size']))
            self._current_bbox_points.extend(
                self._pad_simple_shape_bbox_points_nm(
                    pos, angle, size_nm, ps_layer.offset))

        if self._pad_is_through_hole(pad):
            pad_dict['type'] = 'th'
            drill = padstack.drill
            pad_dict['drillshape'] = self._DRILL_SHAPE_LOOKUP.get(
                drill.shape)
            pad_dict['drillsize'] = self.normalize(drill.diameter)
        else:
            pad_dict['type'] = 'smd'

        pad_dict['offset'] = self.normalize(ps_layer.offset)

        if self.config.include_nets:
            pad_dict['net'] = pad.net.name

        return pad_dict

    def parse_pad(self, pad):
        # type: (...) -> list
        """Mirrors PcbnewParser.parse_pad (kicad.py:500-536), but the
        FlashLayer()/custom_padstack layer-membership logic is entirely
        replaced by the batched presence check in _pad_entries()."""
        pads = []
        for (letters, layer, _ps_layer) in self._pad_entries(pad):
            pad_dict = self.parse_pad_layer(pad, layer)
            if pad_dict is None:
                continue
            pad_dict['layers'] = letters
            pads.append(pad_dict)
        return pads

    def parse_footprints(self):
        # type: () -> list
        """Mirrors PcbnewParser.parse_footprints (kicad.py:629-709)."""
        footprints = []

        all_pads = []
        for f in self.footprints:
            all_pads.extend(f.definition.pads)

        self._pad_presence_cache = self._prefetch_pad_presence(all_pads)

        # One GetPadShapeAsPolygon call per layer covering every pad whose
        # relevant padstack-layer entry is custom/trapezoid/chamfered-rect
        # (all reported as "custom" -- see _PAD_SHAPE_LOOKUP), per the
        # ruling ("batch it: one call per layer for all pads needing
        # polygons"). Uses _pad_entries() -- the same planning logic
        # parse_pad() itself uses -- which is purely local property access
        # (no RPC), so there's no duplicated network cost from computing it
        # here too.
        polygon_pads_by_layer = {BoardLayer.BL_F_Cu: [],
                                 BoardLayer.BL_B_Cu: []}
        for pad in all_pads:
            for (_letters, layer, ps_layer) in self._pad_entries(pad):
                if (ps_layer is not None and
                        ps_layer.shape in self._CUSTOM_POLYGON_SHAPES):
                    polygon_pads_by_layer[layer].append(pad)

        self._pad_polygon_cache = {}
        for layer, pads_needing in polygon_pads_by_layer.items():
            if not pads_needing:
                continue
            fetched = self._fetch_pad_polygons(pads_needing, layer)
            for pad_id, polygon in fetched.items():
                self._pad_polygon_cache[(pad_id, layer)] = polygon

        for f in self.footprints:
            ref = f.reference_field.text.value
            fp_pos = f.position
            fp_angle = f.orientation.degrees

            self._current_bbox_points = []

            # footprint pads
            pads = []
            for pad in f.definition.pads:
                for pad_dict in self.parse_pad(pad):
                    pads.append((pad.number, pad_dict))

            if pads:
                # Try to guess first pin name.
                pads = sorted(pads, key=lambda el: el[0])
                pin1_pads = [p for p in pads if p[0] in
                            ['1', 'A', 'A1', 'P1', 'PAD1']]
                if pin1_pads:
                    pin1_pad_name = pin1_pads[0][0]
                else:
                    # No pads have common first pin name,
                    # pick lexicographically smallest.
                    pin1_pad_name = pads[0][0]
                for pad_name, pad_dict in pads:
                    if pad_name == pin1_pad_name:
                        pad_dict['pin1'] = 1

            pads = [p[1] for p in pads]

            # graphical drawings (copper layers only) + bbox contribution
            # (all layers, per the ruling: "footprint graphic points
            # (excluding text)")
            drawings = []
            for shape in f.definition.shapes:
                self._current_bbox_points.extend(
                    self._shape_bbox_points_nm(shape))
                if shape.layer not in (BoardLayer.BL_F_Cu,
                                       BoardLayer.BL_B_Cu):
                    continue
                for drawing in self.parse_drawing(shape):
                    drawings.append({
                        'layer': ('F' if shape.layer == BoardLayer.BL_F_Cu
                                 else 'B'),
                        'drawing': drawing,
                    })

            bbox = self._footprint_bbox(fp_pos, fp_angle,
                                        self._current_bbox_points)

            # add footprint
            footprints.append({
                'ref': ref,
                'bbox': bbox,
                'pads': pads,
                'drawings': drawings,
                'layer': {
                    BoardLayer.BL_F_Cu: 'F',
                    BoardLayer.BL_B_Cu: 'B',
                }.get(f.layer),
            })

        self._current_bbox_points = []
        return footprints

    def footprint_to_component(self, footprint, extra_fields):
        # type: (...) -> Component
        footprint_name = footprint.definition.id.name

        value = footprint.value_field.text.value
        exclude_from_bom = footprint.attributes.exclude_from_bill_of_materials

        variant = self._get_variant_for_footprint(footprint)
        if variant:
            exclude_from_bom = variant.get(
                'exclude_from_bom', exclude_from_bom)
            override_value = variant.get('fields', {}).get('Value')
            if override_value is not None:
                value = override_value

        attr = 'Virtual' if exclude_from_bom else 'Normal'

        layer = {
            BoardLayer.BL_F_Cu: 'F',
            BoardLayer.BL_B_Cu: 'B',
        }.get(footprint.layer)

        return Component(footprint.reference_field.text.value,
                         value,
                         footprint_name,
                         layer,
                         attr,
                         extra_fields)

    # -- TODO(T5): track/via/zone parsing ---------------------------------

    def parse_tracks(self, tracks, vias, beziers=None, splines=None):
        # type: (list, list, list) -> dict
        """Mirrors PcbnewParser.parse_tracks (ecad/kicad.py:711-753).

        Parses both Track/ArcTrack items (straight segments and arcs on copper
        layers) and Via items (vias on F_Cu and/or B_Cu depending on via type).
        Arcs are computed client-side from ArcTrack.start/mid/end using the
        same geometry helpers as parse_shape (already used in T2/T3).
        """
        result = {BoardLayer.BL_F_Cu: [], BoardLayer.BL_B_Cu: []}

        # Process straight tracks and arc tracks
        for track in tracks:
            layer = track.layer
            if layer not in (BoardLayer.BL_F_Cu, BoardLayer.BL_B_Cu):
                continue

            if isinstance(track, ArcTrack):
                # Arc track: compute center, startangle, endangle, radius
                center = track.center()
                radius = track.radius() if center is not None else 0
                if center is None or radius <= 0:
                    self.logger.info('Degenerate arc track, skipping')
                    continue
                a1, a2 = self._arc_angles(track.start, track.mid,
                                          track.end, center)
                track_dict = {
                    'center': self.normalize(center),
                    'startangle': a1,
                    'endangle': a2,
                    'radius': radius * 1e-6,
                    'width': track.width * 1e-6,
                }
            else:
                # Straight track segment
                track_dict = {
                    'start': self.normalize(track.start),
                    'end': self.normalize(track.end),
                    'width': track.width * 1e-6,
                }

            if self.config.include_nets:
                track_dict['net'] = track.net.name

            result[layer].append(track_dict)

        # Bezier and spline tracks: KiCad flattens them, emitted as straight
        # segments. Spline tracks of varying width are drawn as filled
        # polygons from the item outline instead.
        curves = [b for b in (beziers or []) + (splines or [])
                  if b['layer'] in result]
        centerlines = get_item_centerlines(
            self.board, [b['id'] for b in curves])
        tapered = [b for b in curves
                   if len(centerlines.get(b['id'], (0, [], []))[2]) > 0]
        outlines = get_item_outlines(
            self.board, [b['id'] for b in tapered])
        for curve in curves:
            if curve['id'] not in centerlines:
                continue
            width, lines, widths = centerlines[curve['id']]
            if widths:
                polygons = outlines.get(curve['id'], {}).get(curve['layer'])
                if polygons:
                    for rings in polygons:
                        track_dict = {
                            'polygons': [[[x * 1e-6, y * 1e-6]
                                          for x, y in ring]
                                         for ring in rings],
                            'width': 0,
                        }
                        if self.config.include_nets:
                            track_dict['net'] = curve['net']
                        result[curve['layer']].append(track_dict)
                    continue
            for points in lines:
                for start, end in zip(points, points[1:]):
                    track_dict = {
                        'start': [start[0] * 1e-6, start[1] * 1e-6],
                        'end': [end[0] * 1e-6, end[1] * 1e-6],
                        'width': width * 1e-6,
                    }
                    if self.config.include_nets:
                        track_dict['net'] = curve['net']
                    result[curve['layer']].append(track_dict)

        # Process vias
        for via in vias:
            # Determine tenting (drillsize presence): check padstack.front_outer_layers
            # covering_mode (simplest acceptable: default to tented)
            padstack = via.padstack
            is_tented = True
            try:
                # front_outer_layers has covering_mode property
                covering_mode = padstack.front_outer_layers.covering_mode
                # If covering_mode is not "tented", include drillsize
                # For now, default to tented (simplest acceptable per brief)
            except Exception:
                # If property doesn't exist or fails, default to tented
                pass

            # Via drill comes from pad_stack.drill.diameter.x
            drill_diam = padstack.drill.diameter.x * 1e-6

            # Via width: copper layer size.x (first copper layer entry, or F_Cu/B_Cu entry)
            copper_layers = padstack.copper_layers
            via_width = 0
            if copper_layers:
                via_width = copper_layers[0].size.x * 1e-6

            # Determine which layers this via appears on
            via_type = via.type
            layers_to_add = []

            if via_type == ViaType.VT_THROUGH:
                # Through vias appear on both F and B
                layers_to_add = [BoardLayer.BL_F_Cu, BoardLayer.BL_B_Cu]
            elif via_type in (ViaType.VT_BLIND_BURIED, ViaType.VT_BLIND, ViaType.VT_BURIED, ViaType.VT_MICRO):
                # Blind/buried vias: include on a side only if drill span reaches that outer layer
                drill_start = padstack.drill.start_layer
                drill_end = padstack.drill.end_layer

                # Check if drill reaches F_Cu
                if drill_start == BoardLayer.BL_F_Cu or drill_end == BoardLayer.BL_F_Cu:
                    layers_to_add.append(BoardLayer.BL_F_Cu)
                # Check if drill reaches B_Cu
                if drill_start == BoardLayer.BL_B_Cu or drill_end == BoardLayer.BL_B_Cu:
                    layers_to_add.append(BoardLayer.BL_B_Cu)

            # Create via dict (vias are 0-length segments)
            via_dict = {
                'start': self.normalize(via.position),
                'end': self.normalize(via.position),
                'width': via_width,
            }

            # Add drillsize only if not tented
            if not is_tented:
                via_dict['drillsize'] = drill_diam

            if self.config.include_nets:
                via_dict['net'] = via.net.name

            # Add to all applicable layers
            for layer in layers_to_add:
                result[layer].append(via_dict)

        return {
            'F': result.get(BoardLayer.BL_F_Cu, []),
            'B': result.get(BoardLayer.BL_B_Cu, [])
        }

    def parse_zones(self, zones):
        # type: (list) -> dict
        """Mirrors PcbnewParser.parse_zones (ecad/kicad.py:755-788).

        Parses filled copper zones into polygons. Only zones with
        ZT_COPPER type that are filled are included. Per KiCad 7+, width is
        always 0 (no min thickness applied to fill polygons in rendering).
        """
        result = {BoardLayer.BL_F_Cu: [], BoardLayer.BL_B_Cu: []}

        for zone in zones:
            # Skip if not filled or if it's a graphical/rule area zone.
            # Legacy rendered any filled zone that wasn't a keepout/rule
            # area, which includes teardrops -- ZT_COPPER alone dropped
            # them (final-review #12).
            if (not zone.filled or
                    zone.type not in (ZoneType.ZT_COPPER,
                                      ZoneType.ZT_TEARDROP)):
                continue

            # Zone.filled_polygons is a dict[BoardLayer, list[PolygonWithHoles]]
            filled_polygons = zone.filled_polygons

            # Process F_Cu and B_Cu layers
            for layer in [BoardLayer.BL_F_Cu, BoardLayer.BL_B_Cu]:
                if layer not in filled_polygons:
                    continue

                polygons_on_layer = filled_polygons[layer]
                for polygon in polygons_on_layer:
                    # Convert PolygonWithHoles to polyline-based points using
                    # the same helper as T2/T3 for consistency
                    polygons_list = []
                    polygons_list.append(
                        self._polyline_to_points(polygon.outline))
                    for hole in polygon.holes:
                        polygons_list.append(
                            self._polyline_to_points(hole))

                    zone_dict = {
                        'polygons': polygons_list,
                        'width': 0,  # KiCad 7+ behavior: width is 0
                    }

                    if self.config.include_nets:
                        zone_dict['net'] = zone.net.name

                    result[layer].append(zone_dict)

        return {
            'F': result.get(BoardLayer.BL_F_Cu, []),
            'B': result.get(BoardLayer.BL_B_Cu, [])
        }

    # -- top level ---------------------------------------------------------

    def parse(self):
        from ..errors import ParsingException

        field_set = set(self.config.show_fields)
        field_set.discard('Value')
        field_set.discard('Footprint')
        need_extra_fields = (field_set or
                             self.config.board_variant_whitelist or
                             self.config.board_variant_blacklist or
                             self.config.dnp_field)

        if not self.config.extra_data_file and need_extra_fields:
            self.config.extra_data_file = self.file_name
            self.logger.warn('Assuming extra data file to be the pcb file '
                             'since --extra-data-file was not specified.')

        extra_field_data = None
        if (self.config.extra_data_file and
                os.path.isfile(self.config.extra_data_file)):
            extra_field_data = self.parse_extra_data(
                self.config.extra_data_file, self.config.normalize_field_case)

        if extra_field_data is None and need_extra_fields:
            raise ParsingException(
                'Failed parsing %s' % self.config.extra_data_file)

        title_block = self.board.get_title_block_info()
        title = title_block.title
        revision = title_block.revision
        company = title_block.company
        file_date = title_block.date
        try:
            (title, revision, company, file_date) = (
                self.board.expand_text_variables(
                    [title, revision, company, file_date]))
        except Exception:
            self.logger.info(
                'Failed to expand text variables in title block')

        if not file_date:
            file_mtime = os.path.getmtime(self.file_name)
            file_date = datetime.fromtimestamp(file_mtime).strftime(
                '%Y-%m-%d %H:%M:%S')
        pcb_file_name = os.path.basename(self.file_name)
        if not title:
            # remove .kicad_pcb extension
            title = os.path.splitext(pcb_file_name)[0]

        edges, bbox = self.parse_edges()
        if bbox is None:
            self.logger.error('Please draw pcb outline on the edges '
                              'layer on sheet or any footprint before '
                              'generating BOM.')
            return None, None

        drawings = self.get_all_drawings()

        pcbdata = {
            'edges_bbox': bbox,
            'edges': edges,
            'drawings': {
                'silkscreen': self.parse_drawings_on_layers(
                    drawings, BoardLayer.BL_F_SilkS, BoardLayer.BL_B_SilkS),
                'fabrication': self.parse_drawings_on_layers(
                    drawings, BoardLayer.BL_F_Fab, BoardLayer.BL_B_Fab),
            },
            'footprints': self.parse_footprints(),
            'metadata': {
                'title': title,
                'revision': revision,
                'company': company,
                'date': file_date,
                'variant': self.config.kicad_variant,
            },
            'bom': {},
            'font_data': self.font_parser.get_parsed_font()
        }

        if self.config.include_tracks:
            tracks = list(self.board.get_tracks())
            vias = list(self.board.get_vias())
            beziers = get_bezier_tracks(self.board)
            splines = get_spline_tracks(self.board)
            pcbdata['tracks'] = self.parse_tracks(tracks, vias, beziers,
                                                  splines)
            zones = list(self.board.get_zones())
            pcbdata['zones'] = self.parse_zones(zones)

        if self.config.include_nets:
            pcbdata['nets'] = sorted(net.name for net in self.board.get_nets())

        if extra_field_data and need_extra_fields:
            extra_fields = extra_field_data.fields_by_index
            if extra_fields:
                extra_fields = extra_fields.values()

            if extra_fields is None:
                extra_fields = []
                field_map = extra_field_data.fields_by_ref
                warning_shown = False

                for f in self.footprints:
                    ref = f.reference_field.text.value
                    extra_fields.append(field_map.get(ref, {}))
                    if ref not in field_map:
                        # Some components are on pcb but not in schematic data.
                        # Show a warning about outdated extra data file.
                        self.logger.warn(
                            'Component %s is missing from schematic data.'
                            % ref)
                        warning_shown = True

                if warning_shown:
                    self.logger.warn('Netlist/xml file is likely out of date.')
        else:
            extra_fields = [{}] * len(self.footprints)

        components = [self.footprint_to_component(f, e)
                      for (f, e) in zip(self.footprints, extra_fields)]

        return pcbdata, components
