"""
Minimal, self-contained protobuf wire-format helpers used to talk to KiCad
11's IPC API about features that kicad-python 0.8.0 does not expose:

- Design variants (``kiapi.common.commands.GetCurrentVariant`` /
  ``CurrentVariantResponse``) are entirely absent from the 0.8.0 wheel: there
  is no ``variants_pb2``/``variant_commands_pb2`` module at all.
- ``FootprintVariant`` (per-variant DNP / exclude-from-BOM / field overrides
  on a ``FootprintInstance``, wire field 20) is likewise not declared in the
  0.8.0 wheel's ``board_types_pb2``.

Rather than vendoring and compiling extra ``.proto`` files with ``protoc``
(which would require pinning a matching protobuf/protoc version), this module
hand-encodes/decodes the small number of protobuf messages involved using
plain varint + length-delimited wire-format primitives. This works because:

- ``google.protobuf.Any`` (used for ``ApiRequest.message`` /
  ``ApiResponse.message``) is a well-known type with plain ``type_url``
  (string) and ``value`` (bytes) fields that can be set/read directly,
  without needing the "real" message class registered.
- The KiCad IPC server only cares that the type URL and the wire bytes match
  what it expects; it doesn't care whether the Python message class shipped
  in kicad-python's wheel.
- Protobuf (both the pure-Python and C++/upb backed runtimes) preserves
  "unknown" fields through parse/serialize round-trips, so a
  ``FootprintInstance`` message received from a live KiCad 11 (which knows
  about field 20 "variants") will still carry that field's raw bytes when we
  call ``.SerializeToString()`` on it via kicad-python's older message class,
  even though that class has no Python-level accessor for it.

None of this has been exercised against a live KiCad instance (none is
available in this environment) -- see the smoke-test notes in the T2 report.
"""

from __future__ import absolute_import


# ---------------------------------------------------------------------------
# Generic protobuf wire-format primitives (varint + length-delimited only;
# we never need to emit/parse fixed32/fixed64 payloads for these messages).
# ---------------------------------------------------------------------------

def _write_varint(value):
    # type: (int) -> bytes
    out = bytearray()
    value &= 0xFFFFFFFFFFFFFFFF
    while True:
        b = value & 0x7F
        value >>= 7
        if value:
            out.append(b | 0x80)
        else:
            out.append(b)
            break
    return bytes(out)


def _write_tag(field_number, wire_type):
    # type: (int, int) -> bytes
    return _write_varint((field_number << 3) | wire_type)


def _write_length_delimited(field_number, data):
    # type: (int, bytes) -> bytes
    return _write_tag(field_number, 2) + _write_varint(len(data)) + data


def _read_varint(data, pos):
    # type: (bytes, int) -> tuple
    result = 0
    shift = 0
    length = len(data)
    while True:
        if pos >= length:
            raise ValueError('Truncated varint')
        b = data[pos]
        pos += 1
        result |= (b & 0x7F) << shift
        if not (b & 0x80):
            break
        shift += 7
        if shift > 70:
            raise ValueError('Varint too long')
    return result, pos


def _parse_fields(data):
    # type: (bytes) -> dict
    """Parses raw protobuf bytes into {field_number: [values]}.

    Varint fields are returned as ints, length-delimited fields (strings,
    bytes, embedded messages, packed repeated fields) are returned as raw
    bytes for the caller to interpret, and 32/64-bit fixed fields are
    returned as raw bytes too. Multiple occurrences of the same field number
    are all preserved in encounter order (this is what proto3 "unknown
    field" data and repeated fields both look like on the wire).
    """
    fields = {}
    pos = 0
    length = len(data)
    while pos < length:
        tag, pos = _read_varint(data, pos)
        field_number = tag >> 3
        wire_type = tag & 0x7
        if wire_type == 0:
            value, pos = _read_varint(data, pos)
        elif wire_type == 1:
            value = data[pos:pos + 8]
            pos += 8
        elif wire_type == 2:
            item_len, pos = _read_varint(data, pos)
            value = data[pos:pos + item_len]
            pos += item_len
        elif wire_type == 5:
            value = data[pos:pos + 4]
            pos += 4
        else:
            raise ValueError('Unsupported wire type %d' % wire_type)
        fields.setdefault(field_number, []).append(value)
    return fields


def _get_str(fields, field_number, default=''):
    values = fields.get(field_number)
    if not values:
        return default
    raw = values[-1]
    if isinstance(raw, bytes):
        return raw.decode('utf-8', 'replace')
    return default


def _get_bool(fields, field_number, default=False):
    values = fields.get(field_number)
    if not values:
        return default
    raw = values[-1]
    if isinstance(raw, int):
        return bool(raw)
    return default


# ---------------------------------------------------------------------------
# get_current_variant
# ---------------------------------------------------------------------------

def _send_raw(client, type_url, payload_bytes):
    """Sends a hand-built request through a kipy KiCadClient and returns the
    raw response Any's ``value`` bytes.

    This mirrors ``kipy.client.KiCadClient.send`` (kipy/client.py ~line
    55-85) but builds the outer ``Any`` envelope directly from raw bytes,
    since we don't have generated message classes for the commands this is
    used for.
    """
    from kipy.proto.common import ApiRequest, ApiResponse, ApiStatusCode
    from kipy.errors import ApiError, ConnectionError as KipyConnectionError

    try:
        import pynng
    except ImportError:
        pynng = None

    if not client.connected:
        client._connect()

    envelope = ApiRequest()
    envelope.message.type_url = type_url
    envelope.message.value = payload_bytes
    envelope.header.kicad_token = client._kicad_token
    envelope.header.client_name = client._client_name

    try:
        client._conn.send(envelope.SerializeToString())
    except Exception as e:
        if pynng is not None and isinstance(e, pynng.exceptions.NNGException):
            raise KipyConnectionError(
                'Failed to send command to KiCad: %s' % e)
        raise

    try:
        reply_data = client._conn.recv_msg()
    except Exception as e:
        if pynng is not None and isinstance(e, pynng.exceptions.NNGException):
            raise KipyConnectionError(
                'Error receiving reply from KiCad: %s' % e)
        raise

    reply = ApiResponse()
    reply.ParseFromString(reply_data.bytes)

    if reply.status.status != ApiStatusCode.AS_OK:
        raise ApiError('KiCad returned error: %s' % reply.status.error_message,
                        raw_message=reply.status.error_message,
                        code=reply.status.status)

    if client._kicad_token == '':
        client._kicad_token = reply.header.kicad_token

    return reply.message.value


def get_current_variant(kicad, board):
    """Returns the name of the currently-active design variant for ``board``,
    or ``''`` for the default variant.

    ``kicad-python`` 0.8.0 has no support at all for design variants (no
    ``get_current_variant``/``get_variants`` on ``Board``, and the
    ``GetCurrentVariant``/``CurrentVariantResponse`` messages don't exist in
    the wheel's compiled protobuf modules). This replicates the RPC by hand;
    see the module docstring.

    ``kicad`` (the ``kipy.KiCad`` connection object) is accepted to match the
    call site in ``ibom_ipc.py``, but the client used to actually send the
    request is ``board.client`` since that's a public, documented accessor
    (``kipy.board.Board.client``) whereas ``KiCad``'s client is a private
    attribute.

    Any failure (no live KiCad, RPC error, unexpected wire format, ...)
    results in ``''`` being returned rather than raising, since a variant
    name is a "nice to have" -- losing it just means variant-aware fields
    fall back to their base-variant values.
    """
    try:
        client = board.client
        document_bytes = board.document.SerializeToString()
        command_bytes = _write_length_delimited(1, document_bytes)
        response_bytes = _send_raw(
            client,
            'type.googleapis.com/kiapi.common.commands.GetCurrentVariant',
            command_bytes)
        fields = _parse_fields(response_bytes)
        return _get_str(fields, 1, '')
    except Exception:
        return ''


# ---------------------------------------------------------------------------
# get_footprint_variants
# ---------------------------------------------------------------------------

# FootprintInstance.variants is field 20 (repeated FootprintVariant), not
# declared in the 0.8.0 wheel's board_types_pb2.FootprintInstance message
# (confirmed against kicad/api/proto/board/board_types.proto, which is more
# current than the 0.8.0 wheel). Field numbers inside FootprintVariant itself
# (name=1, do_not_populate=2, exclude_from_bill_of_materials=3,
# exclude_from_position_files=4, exclude_from_simulation=5, fields=6 map).
_FOOTPRINT_VARIANTS_FIELD = 20
_VARIANT_NAME_FIELD = 1
_VARIANT_DNP_FIELD = 2
_VARIANT_EXCLUDE_BOM_FIELD = 3
_VARIANT_FIELDS_MAP_FIELD = 6


def get_footprint_variants(footprint):
    """Returns ``{variant_name: {'dnp': bool, 'exclude_from_bom': bool,
    'fields': {field_name: value}}}`` for a ``kipy.board_types.FootprintInstance``.

    Since kicad-python 0.8.0 has no ``FootprintVariant`` message at all, this
    walks the *raw* serialized bytes of ``footprint.proto`` looking for field
    20 (repeated ``FootprintVariant``), which will be present as an "unknown
    field" if KiCad populated it on the wire, even though the installed
    wheel's message class has no schema entry for it.

    Returns ``{}`` on any error (no live KiCad to test against, unexpected
    wire format, footprint has no variant overrides, etc.) so that callers
    can treat a missing/failed lookup the same as "no variant overrides
    exist".
    """
    try:
        data = footprint.proto.SerializeToString()
        fields = _parse_fields(data)
        raw_variants = fields.get(_FOOTPRINT_VARIANTS_FIELD, [])

        result = {}
        for entry in raw_variants:
            if not isinstance(entry, bytes):
                continue
            variant_fields = _parse_fields(entry)
            name = _get_str(variant_fields, _VARIANT_NAME_FIELD, '')
            if not name:
                continue
            dnp = _get_bool(variant_fields, _VARIANT_DNP_FIELD, False)
            exclude_from_bom = _get_bool(
                variant_fields, _VARIANT_EXCLUDE_BOM_FIELD, False)

            field_overrides = {}
            for map_entry in variant_fields.get(_VARIANT_FIELDS_MAP_FIELD, []):
                if not isinstance(map_entry, bytes):
                    continue
                # map<string, string> entries are encoded as a submessage
                # with key=field 1 (string), value=field 2 (string).
                map_fields = _parse_fields(map_entry)
                key = _get_str(map_fields, 1, '')
                value = _get_str(map_fields, 2, '')
                if key:
                    field_overrides[key] = value

            result[name] = {
                'dnp': dnp,
                'exclude_from_bom': exclude_from_bom,
                'fields': field_overrides,
            }
        return result
    except Exception:
        return {}


# ---------------------------------------------------------------------------
# Bezier tracks and item centerlines (KiCad builds with PCB_BEZIER_TRACK)
# ---------------------------------------------------------------------------

_KOT_PCB_BEZIER_TRACK = 61
_KOT_PCB_SPLINE_TRACK = 62
_BEZIER_TRACK_TYPE_URL = 'type.googleapis.com/kiapi.board.types.BezierTrack'
_SPLINE_TRACK_TYPE_URL = 'type.googleapis.com/kiapi.board.types.SplineTrack'
_GET_ITEM_CENTERLINES_TYPE_URL = \
    'type.googleapis.com/kiapi.board.commands.GetItemCenterlines'
_GET_ITEM_OUTLINES_TYPE_URL = \
    'type.googleapis.com/kiapi.board.commands.GetItemOutlines'


def _get_int64(fields, field_number, default=0):
    values = fields.get(field_number)
    if not values or not isinstance(values[-1], int):
        return default
    value = values[-1]
    return value - (1 << 64) if value >= (1 << 63) else value


def _get_submessage(fields, field_number):
    values = fields.get(field_number)
    if not values or not isinstance(values[-1], bytes):
        return {}
    return _parse_fields(values[-1])


def get_bezier_tracks(board):
    """Returns ``[{'id': str, 'layer': int, 'net': str}]`` for every bezier
    track on ``board``. BezierTrack (KOT 61) is newer than kicad-python's
    wheel, so the Any payloads are decoded by hand (id=1, layer=8, net=9).
    Returns ``[]`` on KiCad builds that don't know the type, or on any error.
    """
    try:
        from kipy.proto.common.commands.editor_commands_pb2 import (
            GetItems, GetItemsResponse)

        command = GetItems()
        command.header.document.CopyFrom(board.document)
        command.types.append(_KOT_PCB_BEZIER_TRACK)
        response = board.client.send(command, GetItemsResponse)

        result = []
        for item in response.items:
            if item.type_url != _BEZIER_TRACK_TYPE_URL:
                continue
            fields = _parse_fields(item.value)
            result.append({
                'id': _get_str(_get_submessage(fields, 1), 1, ''),
                'layer': _get_int64(fields, 8, 0),
                'net': _get_str(_get_submessage(fields, 9), 2, ''),
            })
        return result
    except Exception:
        return []


def get_spline_tracks(board):
    """Returns ``[{'id': str, 'layer': int, 'net': str}]`` for every spline
    track on ``board`` (SplineTrack, KOT 62: id=1, layer=5, net=6).
    Returns ``[]`` on KiCad builds that don't know the type, or on any error.
    """
    try:
        from kipy.proto.common.commands.editor_commands_pb2 import (
            GetItems, GetItemsResponse)

        command = GetItems()
        command.header.document.CopyFrom(board.document)
        command.types.append(_KOT_PCB_SPLINE_TRACK)
        response = board.client.send(command, GetItemsResponse)

        result = []
        for item in response.items:
            if item.type_url != _SPLINE_TRACK_TYPE_URL:
                continue
            fields = _parse_fields(item.value)
            result.append({
                'id': _get_str(_get_submessage(fields, 1), 1, ''),
                'layer': _get_int64(fields, 5, 0),
                'net': _get_str(_get_submessage(fields, 6), 2, ''),
            })
        return result
    except Exception:
        return []


def _parse_polyline_points(raw_line):
    line = _parse_fields(raw_line)
    points = []
    for raw_node in line.get(1, []):
        node = _parse_fields(raw_node)
        if 1 not in node:
            continue
        point = _get_submessage(node, 1)
        points.append((_get_int64(point, 1), _get_int64(point, 2)))
    return points, _get_bool(line, 2)


def get_item_centerlines(board, item_ids):
    """Returns ``{id: (width_nm, [[(x_nm, y_nm), ...], ...], widths)}`` from
    ``GetItemCenterlines``: KiCad flattens each item's centerline at the
    board's max error, so the caller needs no knowledge of the curve type.
    Closed lines get their first point repeated at the end. ``widths`` is the
    per-point width list (nm) of a variable-width item, else empty. Items
    KiCad omits (no centerline) are absent. Returns ``{}`` on any error.
    """
    if not item_ids:
        return {}
    try:
        payload = _write_length_delimited(
            1, board.document.SerializeToString())
        for item_id in item_ids:
            payload += _write_length_delimited(
                2, _write_length_delimited(1, item_id.encode('utf-8')))

        response_bytes = _send_raw(
            board.client, _GET_ITEM_CENTERLINES_TYPE_URL, payload)

        result = {}
        for raw_entry in _parse_fields(response_bytes).get(1, []):
            entry = _parse_fields(raw_entry)
            item_id = _get_str(_get_submessage(entry, 1), 1, '')
            width = _get_int64(_get_submessage(entry, 2), 1, 0)
            lines = []
            for raw_line in entry.get(3, []):
                points, closed = _parse_polyline_points(raw_line)
                if points and closed:
                    points.append(points[0])
                if len(points) >= 2:
                    lines.append(points)
            widths = [_get_int64(_parse_fields(raw_width), 1, 0)
                      for raw_width in entry.get(4, [])]
            if item_id:
                result[item_id] = (width, lines, widths)
        return result
    except Exception:
        return {}


def get_item_outlines(board, item_ids):
    """Returns ``{id: {layer: [[ring, ...], ...]}}`` from ``GetItemOutlines``:
    per item and board layer, a list of polygons, each a list of rings (the
    outline first, then its holes) of ``(x_nm, y_nm)`` points. Items KiCad
    omits are absent. Returns ``{}`` on any error.
    """
    if not item_ids:
        return {}
    try:
        payload = _write_length_delimited(
            1, board.document.SerializeToString())
        for item_id in item_ids:
            payload += _write_length_delimited(
                2, _write_length_delimited(1, item_id.encode('utf-8')))

        response_bytes = _send_raw(
            board.client, _GET_ITEM_OUTLINES_TYPE_URL, payload)

        result = {}
        for raw_entry in _parse_fields(response_bytes).get(1, []):
            entry = _parse_fields(raw_entry)
            item_id = _get_str(_get_submessage(entry, 1), 1, '')
            layer = _get_int64(entry, 2, 0)
            polygons = []
            for raw_polygon in entry.get(3, []):
                polygon = _parse_fields(raw_polygon)
                rings = []
                for raw_ring in polygon.get(1, []) + polygon.get(2, []):
                    points, _ = _parse_polyline_points(raw_ring)
                    if len(points) >= 3:
                        rings.append(points)
                if rings:
                    polygons.append(rings)
            if item_id and polygons:
                result.setdefault(item_id, {})[layer] = polygons
        return result
    except Exception:
        return {}
