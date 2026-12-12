import 'dart:typed_data';

import 'package:dart_mavlink/crc.dart';
import 'package:dart_mavlink/dialects/common.dart';
import 'package:dart_mavlink/mavlink_frame.dart';
import 'package:dart_mavlink/mavlink_ftp.dart';
import 'package:dart_mavlink/mavlink_parser.dart';
import 'package:dart_mavlink/mavlink_signature.dart';
import 'package:test/test.dart';

Heartbeat _heartbeat() => Heartbeat(
      customMode: 0,
      type: mavTypeQuadrotor,
      autopilot: mavAutopilotArdupilotmega,
      baseMode: 0,
      systemStatus: mavStateStandby,
      mavlinkVersion: 3,
    );

class _Parsed {
  final frames = <MavlinkFrame>[];
  final errors = <Object>[];
}

/// Parse [bytes]; collect frames and errors.
Future<_Parsed> _parseAll(Uint8List bytes) async {
  final parser = MavlinkParser(MavlinkDialectCommon());
  final out = _Parsed();
  final sub = parser.stream.listen(out.frames.add, onError: out.errors.add);
  parser.parse(bytes);
  await Future<void>.delayed(Duration.zero);
  await sub.cancel();
  return out;
}

void main() {
  group('parser', () {
    test('drops an unknown message id quietly, not as a bad CRC', () async {
      // A v2 frame for message 60000 (not in the dialect), then a heartbeat.
      final unknown = Uint8List.fromList([
        0xFD, 2, 0, 0, 0, 1, 1, 0x60, 0xEA, 0x00, 0xAA, 0xBB, 0x12, 0x34, //
      ]);
      final hb = MavlinkFrame.v2(1, 1, 1, _heartbeat()).serialize();
      final parsed = await _parseAll(Uint8List.fromList([...unknown, ...hb]));
      final frames = parsed.frames;
      final errors = parsed.errors;

      expect(errors, isEmpty);
      expect(frames, hasLength(1));
      expect(frames.single.message, isA<Heartbeat>());
    });

    test('drops a frame with an unknown incompatibility flag', () async {
      final hb = MavlinkFrame.v2(1, 1, 1, _heartbeat()).serialize();
      // Set iflag 0x02 (not MAVLINK_IFLAG_SIGNED) and fix the CRC so only
      // the flag is wrong.
      hb[2] = 0x02;
      final len = hb[1];
      final crc = CrcX25();
      for (var i = 1; i < 10 + len; i++) {
        crc.accumulate(hb[i]);
      }
      crc.accumulate(_heartbeat().mavlinkCrcExtra);
      hb[10 + len] = crc.crc & 0xFF;
      hb[11 + len] = (crc.crc >> 8) & 0xFF;

      final parsed = await _parseAll(hb);
      final frames = parsed.frames;
      final errors = parsed.errors;
      expect(frames, isEmpty);
      expect(errors, isEmpty);
    });
  });

  group('signing timestamps (mavlink_signature_check rules)', () {
    final key = Uint8List.fromList(List.generate(32, (i) => i));
    final header = Uint8List.fromList([1, 2, 3, 4, 5, 6, 7, 8, 9]);
    final payload = Uint8List.fromList([10, 20, 30]);
    const tenMicrosPerMinute = 6000000;

    bool verify(MavlinkSignatureManager m, int ts, {int link = 1}) {
      final sig = m.calculateSignature(
        header: header,
        payload: payload,
        crcLow: 0x12,
        crcHigh: 0x34,
        linkId: link,
        timestamp48: ts,
      );
      return m.verifySignature(
        header: header,
        payload: payload,
        crcLow: 0x12,
        crcHigh: 0x34,
        linkId: link,
        timestamp48: ts,
        signature: sig,
        systemId: 1,
        componentId: 1,
      );
    }

    MavlinkSignatureManager manager() => MavlinkSignatureManager(
        MavlinkSignatureConfig(secretKey: key, linkId: 0));

    test('accepts a peer whose clock is ahead, and sends after it', () {
      final m = manager();
      final ahead = m.generateTimestamp() + 10 * tenMicrosPerMinute;
      expect(verify(m, ahead), isTrue);
      expect(m.generateTimestamp(), greaterThan(ahead));
    });

    test('refuses a new stream more than a minute old', () {
      final m = manager();
      final stale = m.generateTimestamp() - 2 * tenMicrosPerMinute;
      expect(verify(m, stale), isFalse);
    });

    test('accepts a new stream less than a minute old', () {
      final m = manager();
      final recent = m.generateTimestamp() - tenMicrosPerMinute ~/ 2;
      expect(verify(m, recent), isTrue);
    });

    test('an established stream must keep increasing', () {
      final m = manager();
      final t = m.generateTimestamp();
      expect(verify(m, t), isTrue);
      expect(verify(m, t), isFalse);
      expect(verify(m, t + 1), isTrue);
    });
  });

  group('FtpPayload.fromBytes', () {
    Uint8List reply(int size, int dataBytes) {
      final bytes = Uint8List(251);
      final h = FtpHeader(
        seqNumber: 7,
        session: 1,
        opcode: FtpOpcode.ack,
        size: size,
        reqOpcode: FtpOpcode.burstReadFile,
        offset: 956,
      ).toBytes();
      bytes.setRange(0, FtpHeader.headerSize, h);
      for (var i = 0; i < dataBytes; i++) {
        bytes[FtpHeader.headerSize + i] = i + 1;
      }
      return bytes;
    }

    test('data is the declared size, not the padded block', () {
      final p = FtpPayload.fromBytes(reply(44, 44));
      expect(p.data, hasLength(44));
      expect(p.data.first, 1);
      expect(p.data.last, 44);
    });

    test('a size past the received bytes is clamped', () {
      final short = reply(200, 30).sublist(0, FtpHeader.headerSize + 30);
      expect(FtpPayload.fromBytes(short).data, hasLength(30));
    });
  });

  test('a v1 frame for a message id above 255 goes out as MAVLink 2', () async {
    final msg = ProtocolVersion(
      version: 200,
      minVersion: 100,
      maxVersion: 200,
      specVersionHash: List.filled(8, 1),
      libraryVersionHash: List.filled(8, 2),
    );
    final bytes = MavlinkFrame.v1(0, 1, 1, msg).serialize();
    expect(bytes.first, MavlinkFrame.mavlinkStxV2);

    final parsed = await _parseAll(bytes);
    final frames = parsed.frames;
    final errors = parsed.errors;
    expect(errors, isEmpty);
    expect(frames.single.message, isA<ProtocolVersion>());
    expect((frames.single.message as ProtocolVersion).version, 200);
  });
}
