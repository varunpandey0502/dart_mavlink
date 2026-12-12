import 'dart:typed_data';

import 'package:dart_mavlink/dialects/common.dart';
import 'package:test/test.dart';

/// MAVLink 2 trims trailing zero bytes from payloads, so `parse` pads a
/// short payload back to the encoded length. It used to copy from
/// `data_.buffer` at offset 0, ignoring the view's offset, so a payload
/// passed as a view into a larger buffer (a log file, a receive buffer)
/// decoded from the wrong bytes.
void main() {
  test('pads a trimmed payload from the view, not the buffer start', () {
    // GPS_RAW_INT with no fix, trimmed to 29 bytes as an autopilot sends it.
    final payload = ByteData(29)
      ..setUint64(0, 5000000, Endian.little) // time_usec
      ..setUint16(20, 10000, Endian.little) // eph
      ..setUint16(22, 65535, Endian.little) // epv
      ..setUint8(28, 1); // fix_type
    // Unrelated bytes before it in the same buffer.
    final buffer = Uint8List(64)..fillRange(0, 35, 0xAB);
    buffer.setRange(35, 64, payload.buffer.asUint8List());

    final msg = GpsRawInt.parse(ByteData.view(buffer.buffer, 35, 29));

    expect(msg.timeUsec, 5000000);
    expect(msg.lat, 0);
    expect(msg.lon, 0);
    expect(msg.eph, 10000);
    expect(msg.fixType, 1);
    expect(msg.satellitesVisible, 0);
  });

  test('a full-length payload view still decodes in place', () {
    final full = ByteData(GpsRawInt.mavlinkEncodedLength)
      ..setInt32(8, 129716000, Endian.little)
      ..setUint8(28, 3);
    final buffer = Uint8List(8 + full.lengthInBytes)
      ..setRange(8, 8 + full.lengthInBytes, full.buffer.asUint8List());

    final msg =
        GpsRawInt.parse(ByteData.view(buffer.buffer, 8, full.lengthInBytes));

    expect(msg.lat, 129716000);
    expect(msg.fixType, 3);
  });
}
