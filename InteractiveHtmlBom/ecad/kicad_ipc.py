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
from datetime import datetime

from kipy.board_types import (
    BoardArc,
    BoardBezier,
    BoardCircle,
    BoardLayer,
    BoardPolygon,
    BoardRectangle,
    BoardSegment,
    Field,
)

from .common import BoundingBox, Component, EcadParser, ExtraFieldData
from .kicad_extra import find_latest_schematic_data, parse_schematic_data
from .kicad_ipc_wire import get_footprint_variants
from ..core.fontparser import FontParser


class IpcParser(EcadParser):

    def __init__(self, file_name, config, logger, board):
        super(IpcParser, self).__init__(file_name, config, logger)
        self.board = board
        # Fetched once and cached so later parsing steps (T3/T4/T5) can
        # reuse these lists instead of round-tripping to KiCad per item.
        # type: list[kipy.board_types.FootprintInstance]
        self.footprints = list(board.get_footprints())
        self.font_parser = FontParser()
        self._variant_cache = {}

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
            start_angle = shape.start_angle()
            end_angle = shape.end_angle()
            if start_angle is None or end_angle is None:
                self.logger.info('Degenerate arc shape, skipping')
                return None
            a1 = math.degrees(start_angle)
            a2 = math.degrees(end_angle)
            if a2 < a1:
                a1, a2 = a2, a1
            return {
                'type': 'arc',
                'start': self.normalize(center),
                'radius': radius * 1e-6,
                'startangle': round(a1, 2),
                'endangle': round(a2, 2),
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

        shapes = list(self.board.get_shapes())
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

    # -- TODO(T3): text/drawing parsing ---------------------------------

    def parse_text(self, text):
        # TODO(T3): decompose text (stroke/outline font, knockout, etc.)
        # into the drawing dict format described in DATAFORMAT.md, mirroring
        # PcbnewParser.parse_text (ecad/kicad.py). Needs
        # KiCad.get_text_as_shapes()/get_text_extents() since kipy has no
        # SWIG-style TransformToSegmentList()/GetEffectiveTextShape().
        return None

    def parse_drawing(self, d):
        # TODO(T3): dispatch a board/footprint shape, text, dimension, or
        # barcode item to parse_shape/parse_text/parse_dimension/
        # parse_barcode and return the list of resulting drawing dicts,
        # mirroring PcbnewParser.parse_drawing (ecad/kicad.py).
        return []

    def parse_drawings_on_layers(self, drawings, f_layer, b_layer):
        # TODO(T3): split `drawings` (as produced by get_all_drawings) into
        # F/B lists of parsed drawing dicts for the given layer pair,
        # mirroring PcbnewParser.parse_drawings_on_layers (ecad/kicad.py).
        return {'F': [], 'B': []}

    def get_all_drawings(self):
        # TODO(T3): collect (kind, item) tuples for all board + footprint
        # drawings/text/fields (silkscreen + fabrication layers), mirroring
        # PcbnewParser.get_all_drawings (ecad/kicad.py). `kind` is used by
        # parse_drawings_on_layers to flag reference/value text.
        return []

    # -- TODO(T4): footprint/pad parsing ---------------------------------

    def parse_footprints(self):
        # TODO(T4): parse pads (via Board.get_pad_shapes_as_polygons()) and
        # copper-layer graphical items for each footprint into the dict
        # format described in DATAFORMAT.md, mirroring
        # PcbnewParser.parse_footprints (ecad/kicad.py). Use self.footprints
        # (cached in __init__) rather than re-fetching.
        return []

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

    def parse_tracks(self, tracks, vias):
        # TODO(T5): parse Track/ArcTrack/Via items into the F/B dict format
        # described in DATAFORMAT.md, mirroring PcbnewParser.parse_tracks
        # (ecad/kicad.py). Note kipy separates tracks (Board.get_tracks(),
        # which also includes ArcTrack) from vias (Board.get_vias()),
        # unlike legacy pcbnew's single GetTracks() list.
        return {'F': [], 'B': []}

    def parse_zones(self, zones):
        # TODO(T5): parse filled Zone polygons (Zone.filled_polygons) into
        # the F/B dict format described in DATAFORMAT.md, mirroring
        # PcbnewParser.parse_zones (ecad/kicad.py).
        return {'F': [], 'B': []}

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
            pcbdata['tracks'] = self.parse_tracks(tracks, vias)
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
