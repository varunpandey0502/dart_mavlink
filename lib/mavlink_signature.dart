library dart_mavlink;

import 'dart:typed_data';
import 'package:crypto/crypto.dart';

/// Policy for handling unsigned or incorrectly signed packets
enum SignatureAcceptPolicy {
  /// Accept only correctly signed packets
  signedOnly,

  /// Accept unsigned packets but reject incorrectly signed packets
  acceptUnsigned,

  /// Accept all packets (no signature verification)
  acceptAll,
}

/// RADIO_STATUS message id. SiK telemetry radios inject this unsigned even
/// on an otherwise-signed link, so it is allowlisted by default — matching
/// QGC's `insecureConnectionAcceptUnsignedCallback`.
const int kMsgIdRadioStatus = 109;

/// Configuration for MAVLink message signing
class MavlinkSignatureConfig {
  /// 32-byte secret key for signature generation/verification
  final Uint8List secretKey;

  /// Link ID for this communication channel
  final int linkId;

  /// Policy for accepting unsigned/incorrectly signed packets
  final SignatureAcceptPolicy acceptPolicy;

  /// Message IDs accepted even when unsigned under
  /// [SignatureAcceptPolicy.signedOnly].
  ///
  /// Defaults to `{109}` (RADIO_STATUS), which SiK radios emit unsigned on
  /// the GCS-side link regardless of the vehicle's signing state. Without
  /// this, `signedOnly` is unusable on radio links — the very links that
  /// most need signing. An incorrectly *signed* packet is still rejected;
  /// the allowlist only relaxes the "must be signed" requirement, and only
  /// for these ids.
  final Set<int> unsignedAllowlist;

  MavlinkSignatureConfig({
    required this.secretKey,
    required this.linkId,
    this.acceptPolicy = SignatureAcceptPolicy.signedOnly,
    Set<int>? unsignedAllowlist,
  }) : unsignedAllowlist = unsignedAllowlist ?? const {kMsgIdRadioStatus} {
    if (secretKey.length != 32) {
      throw ArgumentError('Secret key must be exactly 32 bytes');
    }
    if (linkId < 0 || linkId > 255) {
      throw ArgumentError('Link ID must be 0-255');
    }
  }
}

/// Manages MAVLink message signing and verification
class MavlinkSignatureManager {
  static const int _timestampEpochOffset = 1420070400; // Jan 1, 2015 GMT in Unix time
  static const int _timestampMaxSkew = 6000000; // 1 minute in 10µs units
  static const int _signatureLength = 6; // First 48 bits of SHA-256

  final MavlinkSignatureConfig config;

  /// Current timestamp counter (48-bit value in 10µs units since Jan 1, 2015)
  int _currentTimestamp = 0;

  /// Map of last seen timestamps per link (key: "sysId:compId:linkId")
  final Map<String, int> _lastTimestamps = {};

  MavlinkSignatureManager(this.config) {
    // Initialize timestamp to current time
    _currentTimestamp = _getCurrentTimestamp48();
  }

  /// Get current timestamp in 48-bit 10µs units since Jan 1, 2015 GMT
  int _getCurrentTimestamp48() {
    final now = DateTime.now().toUtc();
    final microsSinceEpoch = now.microsecondsSinceEpoch;

    // Convert to 10µs units since MAVLink epoch (Jan 1, 2015)
    final tenMicrosSinceMavlinkEpoch = (microsSinceEpoch - (_timestampEpochOffset * 1000000)) ~/ 10;

    // Mask to 48 bits
    return tenMicrosSinceMavlinkEpoch & 0xFFFFFFFFFFFF;
  }

  /// Generate next timestamp (monotonically increasing)
  int generateTimestamp() {
    final currentTime = _getCurrentTimestamp48();

    // Ensure timestamp is monotonically increasing
    if (currentTime > _currentTimestamp) {
      _currentTimestamp = currentTime;
    } else {
      _currentTimestamp++;
    }

    // Mask to 48 bits
    _currentTimestamp &= 0xFFFFFFFFFFFF;

    return _currentTimestamp;
  }

  /// Calculate signature for a message
  ///
  /// Returns the first 48 bits (6 bytes) of SHA-256(secret_key + header + payload + CRC + linkID + timestamp)
  Uint8List calculateSignature({
    required Uint8List header,
    required Uint8List payload,
    required int crcLow,
    required int crcHigh,
    required int linkId,
    required int timestamp48,
  }) {
    final buffer = BytesBuilder();

    // Add secret key
    buffer.add(config.secretKey);

    // Add header
    buffer.add(header);

    // Add payload
    buffer.add(payload);

    // Add CRC (2 bytes, little-endian)
    buffer.addByte(crcLow & 0xFF);
    buffer.addByte(crcHigh & 0xFF);

    // Add link ID (1 byte)
    buffer.addByte(linkId & 0xFF);

    // Add timestamp (6 bytes, little-endian)
    for (int i = 0; i < 6; i++) {
      buffer.addByte((timestamp48 >> (i * 8)) & 0xFF);
    }

    // Calculate SHA-256
    final hash = sha256.convert(buffer.toBytes());

    // Return first 48 bits (6 bytes)
    return Uint8List.fromList(hash.bytes.sublist(0, _signatureLength));
  }

  /// Verify signature of a received message
  ///
  /// Returns true if signature is valid and timestamp is acceptable
  bool verifySignature({
    required Uint8List header,
    required Uint8List payload,
    required int crcLow,
    required int crcHigh,
    required int linkId,
    required int timestamp48,
    required Uint8List signature,
    required int systemId,
    required int componentId,
  }) {
    // Check signature length
    if (signature.length != _signatureLength) {
      return false;
    }

    // Calculate expected signature
    final expectedSignature = calculateSignature(
      header: header,
      payload: payload,
      crcLow: crcLow,
      crcHigh: crcHigh,
      linkId: linkId,
      timestamp48: timestamp48,
    );

    // Compare signatures (constant-time comparison)
    bool signaturesMatch = true;
    for (int i = 0; i < _signatureLength; i++) {
      if (expectedSignature[i] != signature[i]) {
        signaturesMatch = false;
      }
    }

    if (!signaturesMatch) {
      return false;
    }

    // Check timestamp
    return _verifyTimestamp(
      timestamp48: timestamp48,
      systemId: systemId,
      componentId: componentId,
      linkId: linkId,
    );
  }

  /// Verify timestamp is acceptable (not too old, not in the future, monotonically increasing)
  bool _verifyTimestamp({
    required int timestamp48,
    required int systemId,
    required int componentId,
    required int linkId,
  }) {
    // Same rules as the reference C library (mavlink_signature_check), which
    // ArduPilot and PX4 use: a stream (sysid, compid, link id) must keep
    // increasing; a new stream is refused only when it is more than a minute
    // OLDER than this side's signing timestamp. A timestamp ahead of our
    // clock is fine — the other side's clock (GPS time, a laptop with the
    // right time) may simply be ahead of ours. Checking every packet against
    // the local wall clock in both directions made a link with a clock more
    // than a minute out drop every signed packet.
    final linkKey = '$systemId:$componentId:$linkId';
    final lastTimestamp = _lastTimestamps[linkKey];
    if (lastTimestamp == null) {
      final now = _getCurrentTimestamp48();
      final reference = now > _currentTimestamp ? now : _currentTimestamp;
      if (timestamp48 + _timestampMaxSkew < reference) {
        return false;
      }
    } else if (timestamp48 <= lastTimestamp) {
      return false; // replayed or out of order
    }

    _lastTimestamps[linkKey] = timestamp48;
    // Our next timestamp must be at least this one, as in the C library, so
    // a peer whose clock is ahead keeps accepting what we send.
    if (timestamp48 > _currentTimestamp) {
      _currentTimestamp = timestamp48;
    }
    return true;
  }

  bool shouldAcceptPacket({
    required bool isSigned,
    required bool signatureValid,
    int? messageId,
  }) {
    switch (config.acceptPolicy) {
      case SignatureAcceptPolicy.signedOnly:
        if (isSigned) return signatureValid;
        // Unsigned: accept only if explicitly allowlisted. An incorrectly
        // signed packet never reaches here as unsigned, so the allowlist
        // can't be abused to slip a forged signature past verification.
        return messageId != null &&
            config.unsignedAllowlist.contains(messageId);

      case SignatureAcceptPolicy.acceptUnsigned:
        if (!isSigned) {
          return true; // Accept unsigned
        }
        return signatureValid; // Reject incorrectly signed

      case SignatureAcceptPolicy.acceptAll:
        return true;
    }
  }
}
