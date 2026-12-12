library dart_mavlink;

import 'dart:async';
import 'dart:typed_data';

import 'crc.dart';
import 'mavlink_dialect.dart';
import 'mavlink_frame.dart';
import 'mavlink_version.dart';
import 'mavlink_signature.dart';

enum _ParserState {
  init,
  waitPayloadLength,
  waitIncompatibilityFalgs,
  waitCompatibilityFlags,
  waitPacketSequence,
  waitSystemId,
  waitComponentId,
  waitMessageIdLow,
  waitMessageIdMiddle,
  waitMessageIdHigh,
  waitPayloadEnd,
  waitCrcLowByte,
  waitCrcHighByte,
  waitSignatureLinkId,
  waitSignatureTimestamp,
  waitSignatureValue,
}

class MavlinkParser {
  static const _mavlinkMaximumPayloadSize = 255;
  static const _mavlinkIflagSigned = 0x01;

  final _streamController = StreamController<MavlinkFrame>();

  _ParserState _state = _ParserState.init;

  MavlinkVersion _version = MavlinkVersion.v1;
  int _payloadLength = -1;
  int _incompatibilityFlags = -1;
  int _compatibilityFlags = -1;
  int _sequence = -1;
  int _systemId = -1;
  int _componentId = -1;
  int _messageIdLow = -1;
  int _messageIdMiddle = -1;
  int _messageIdHigh = -1;
  int _messageId = -1;
  final Uint8List _payload = Uint8List(_mavlinkMaximumPayloadSize);
  int _payloadCursor = -1;
  int _crcLowByte = -1;
  int _crcHighByte = -1;

  // Signature fields
  int _signatureLinkId = -1;
  final Uint8List _signatureTimestamp = Uint8List(6);
  int _signatureTimestampCursor = -1;
  final Uint8List _signatureValue = Uint8List(6);
  int _signatureValueCursor = -1;

  final MavlinkDialect _dialect;
  final MavlinkSignatureManager? _signatureManager;

  MavlinkParser(this._dialect, {MavlinkSignatureManager? signatureManager})
      : _signatureManager = signatureManager;

  void _resetContext() {
    _version = MavlinkVersion.v1;
    _payloadLength = -1;
    _incompatibilityFlags = -1;
    _compatibilityFlags = -1;
    _sequence = -1;
    _systemId = -1;
    _componentId = -1;
    _messageIdLow = -1;
    _messageIdMiddle = -1;
    _messageIdHigh = -1;
    _messageId = -1;
    _payloadCursor = -1;
    _crcLowByte = -1;
    _crcHighByte = -1;
    _signatureLinkId = -1;
    _signatureTimestampCursor = -1;
    _signatureValueCursor = -1;
  }

  bool _checkCRC() {
    var header = (_version == MavlinkVersion.v1)
      ? [_payloadLength, _sequence, _systemId, _componentId, _messageId]
      : [_payloadLength, _incompatibilityFlags, _compatibilityFlags, _sequence, _systemId, _componentId, _messageIdLow, _messageIdMiddle, _messageIdHigh];

    var crc = CrcX25();

    for (int d in header) {
      crc.accumulate(d & 0xff);
    }

    for (int i = 0; i < _payloadLength; i++) {
      var d = _payload[i];
      crc.accumulate(d & 0xff);
    }

    var crcExt = _dialect.crcExtra(_messageId);
    if (crcExt == -1) {
      return false;
    }
    crc.accumulate(crcExt);

    return crc.crc == ((_crcHighByte) << 8) ^ (_crcLowByte);
  }

  void parse(Uint8List data) {
    for (int d in data) {
      switch (_state) {
      case _ParserState.init:
        switch (d) {
        case MavlinkFrame.mavlinkStxV1:
          _version = MavlinkVersion.v1;
          _state = _ParserState.waitPayloadLength;
          break;
        case MavlinkFrame.mavlinkStxV2:
          _version = MavlinkVersion.v2;
          _state = _ParserState.waitPayloadLength;
          break;
        default:
          // Skip the byte
        }
        break;
      case _ParserState.waitPayloadLength:
        _payloadLength = d;
        if (_version == MavlinkVersion.v1) {
          _state = _ParserState.waitPacketSequence;
        } else {
          // For MAVLink v2
          _state = _ParserState.waitIncompatibilityFalgs;
        }
        break;
      case _ParserState.waitIncompatibilityFalgs:
        // For MAVLink v2
        _incompatibilityFlags = d;
        _state = _ParserState.waitCompatibilityFlags;
        break;
      case _ParserState.waitCompatibilityFlags:
        // For MAVLink v2
        _compatibilityFlags = d;
        _state = _ParserState.waitPacketSequence;
        break;
      case _ParserState.waitPacketSequence:
        _sequence = d;
        _state = _ParserState.waitSystemId;
        break;
      case _ParserState.waitSystemId:
        _systemId = d;
        _state = _ParserState.waitComponentId;
        break;
      case _ParserState.waitComponentId:
        _componentId = d;
        if (_version == MavlinkVersion.v1) {
          _state = _ParserState.waitMessageIdHigh;
        } else {
          _state = _ParserState.waitMessageIdLow;
        }
        break;
      case _ParserState.waitMessageIdLow:
        // For MAVLink v2
        _messageIdLow = d;
        _state = _ParserState.waitMessageIdMiddle;
        break;
      case _ParserState.waitMessageIdMiddle:
        // For MAVLink v2
        _messageIdMiddle = d;
        _state = _ParserState.waitMessageIdHigh;
        break;
      case _ParserState.waitMessageIdHigh:
        if (_version == MavlinkVersion.v1) {
          _messageId = d;
        } else {
          // For MAVLink v2
          _messageIdHigh = d;
          _messageId = (_messageIdHigh << 16) ^ (_messageIdMiddle << 8) ^ _messageIdLow;
        }

        if (_payloadLength == 0) {
          _state = _ParserState.waitCrcLowByte;
        } else {
          _state = _ParserState.waitPayloadEnd;
          _payloadCursor = 0;
        }
        break;
      case _ParserState.waitPayloadEnd:
        if (_payloadCursor < _payloadLength) {
          _payload[_payloadCursor++] = d;
        }

        if (_payloadCursor == _payloadLength) {
          _state = _ParserState.waitCrcLowByte;
        }
        break;
      case _ParserState.waitCrcLowByte:
        _crcLowByte = d;
        _state = _ParserState.waitCrcHighByte;
        break;
      case _ParserState.waitCrcHighByte:
        _crcHighByte = d;

        if (_version == MavlinkVersion.v2) {
          if ((_incompatibilityFlags & _mavlinkIflagSigned) != 0) {
            // Packet is signed, read signature (13 bytes)
            _state = _ParserState.waitSignatureLinkId;
            break;
          }
        }

        // Packet is not signed, process it
        _addMavlinkFrameToStream(isSigned: false);

        _resetContext();
        _state = _ParserState.init;
        break;

      case _ParserState.waitSignatureLinkId:
        _signatureLinkId = d;
        _signatureTimestampCursor = 0;
        _state = _ParserState.waitSignatureTimestamp;
        break;

      case _ParserState.waitSignatureTimestamp:
        _signatureTimestamp[_signatureTimestampCursor++] = d;
        if (_signatureTimestampCursor == 6) {
          _signatureValueCursor = 0;
          _state = _ParserState.waitSignatureValue;
        }
        break;

      case _ParserState.waitSignatureValue:
        _signatureValue[_signatureValueCursor++] = d;
        if (_signatureValueCursor == 6) {
          // Got complete signature, verify and process
          _addMavlinkFrameToStream(isSigned: true);

          _resetContext();
          _state = _ParserState.init;
        }
        break;
      }
    }
  }

  bool _addMavlinkFrameToStream({required bool isSigned}) {
    // A message id this dialect doesn't know has no CRC_EXTRA, so its CRC
    // can't be checked. Drop it quietly: newer-firmware messages are routine
    // on a healthy link, and reporting them as bad CRCs read as line noise
    // or a wrong baud rate to the consumer.
    if (_dialect.crcExtra(_messageId) == -1) {
      return false;
    }

    // MAVLink 2: a packet with incompatibility flags this library doesn't
    // implement must be discarded (only MAVLINK_IFLAG_SIGNED is known).
    if (_version == MavlinkVersion.v2 &&
        (_incompatibilityFlags & ~_mavlinkIflagSigned) != 0) {
      return false;
    }

    // check CRC bytes.
    if (!_checkCRC()) {
      // Bad CRC: drop the packet, but TELL the consumer. A wrong baud rate
      // or line noise produces a continuous stream of these; silently
      // returning false made that indistinguishable from a silent link
      // (GCS ISS-214). Consumers rate-limit their own reporting.
      _streamController.addError(
          MavlinkParseError.badCrc(messageId: _messageId));
      return false;
    }

    // Handle signature verification if packet is signed
    bool signatureValid = false;
    if (isSigned) {
      if (_signatureManager != null) {
        // Extract timestamp from bytes (little-endian 48-bit)
        int timestamp48 = 0;
        for (int i = 0; i < 6; i++) {
          timestamp48 |= (_signatureTimestamp[i] & 0xFF) << (i * 8);
        }

        // Build header for signature verification
        final header = (_version == MavlinkVersion.v1)
            ? Uint8List.fromList([_payloadLength, _sequence, _systemId, _componentId, _messageId])
            : Uint8List.fromList([
                _payloadLength,
                _incompatibilityFlags,
                _compatibilityFlags,
                _sequence,
                _systemId,
                _componentId,
                _messageIdLow,
                _messageIdMiddle,
                _messageIdHigh
              ]);

        // Verify signature
        signatureValid = _signatureManager!.verifySignature(
          header: header,
          payload: Uint8List.fromList(_payload.sublist(0, _payloadLength)),
          crcLow: _crcLowByte,
          crcHigh: _crcHighByte,
          linkId: _signatureLinkId,
          timestamp48: timestamp48,
          signature: _signatureValue,
          systemId: _systemId,
          componentId: _componentId,
        );
      }

      // Check if packet should be accepted based on signature policy
      if (_signatureManager != null) {
        if (!_signatureManager!.shouldAcceptPacket(
            isSigned: true,
            signatureValid: signatureValid,
            messageId: _messageId)) {
          // Reject packet due to signature policy — surfaced so a wrong
          // signing key / replay-window skew isn't a silent dead link.
          _streamController.addError(MavlinkParseError.signatureRejected(
              messageId: _messageId, signatureValid: signatureValid));
          return false;
        }
      }
    } else {
      // Unsigned packet
      if (_signatureManager != null) {
        if (!_signatureManager!.shouldAcceptPacket(
            isSigned: false,
            signatureValid: false,
            messageId: _messageId)) {
          // Reject unsigned packet due to policy (signedOnly).
          _streamController.addError(MavlinkParseError.unsignedRejected(
              messageId: _messageId));
          return false;
        }
      }
    }

    var message = _dialect.parse(_messageId, _payload.buffer.asByteData(0, _payloadLength));
    if (message == null) {
      return false;
    }

    // Got a Mavlink Frame data.
    var frame = MavlinkFrame(_version, _sequence, _systemId, _componentId, message);
    _streamController.add(frame);
    return true;
  }

  Stream<MavlinkFrame> get stream => _streamController.stream;

  /// Closes [stream]. Call when the link this parser reads is torn down.
  Future<void> close() => _streamController.close();
}

/// Structured parse-layer error emitted on the parser's stream when a packet
/// is dropped for a reason the consumer should be able to see (GCS ISS-214).
///
/// Emitted via `addError`, so `Stream.listen(onError: ...)` receives it; a
/// consumer that ignores errors behaves exactly as before this class existed.
class MavlinkParseError {
  MavlinkParseError._(this.kind, this.messageId, this.detail);

  factory MavlinkParseError.badCrc({required int messageId}) =>
      MavlinkParseError._(MavlinkParseErrorKind.badCrc, messageId,
          'CRC check failed — line noise or wrong baud rate');

  factory MavlinkParseError.signatureRejected(
          {required int messageId, required bool signatureValid}) =>
      MavlinkParseError._(
          MavlinkParseErrorKind.signatureRejected,
          messageId,
          signatureValid
              ? 'signed packet rejected by policy'
              : 'signature verification failed — key mismatch or timestamp skew');

  factory MavlinkParseError.unsignedRejected({required int messageId}) =>
      MavlinkParseError._(MavlinkParseErrorKind.unsignedRejected, messageId,
          'unsigned packet rejected (signedOnly policy)');

  final MavlinkParseErrorKind kind;
  final int messageId;
  final String detail;

  @override
  String toString() => 'MavlinkParseError(${kind.name}, msg $messageId): $detail';
}

enum MavlinkParseErrorKind { badCrc, signatureRejected, unsignedRejected }
