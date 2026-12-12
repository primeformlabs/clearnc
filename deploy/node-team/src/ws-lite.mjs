/**
 * Minimal, zero-dependency RFC 6455 WebSocket server handler for Node.js `http.Server` upgrades.
 *
 * Supports:
 * - Standard SHA-1 Sec-WebSocket-Accept handshake
 * - Masked client frames (text, continuation, ping, pong, close) with 7-bit, 16-bit, and 64-bit lengths
 * - Unmasked server text, pong, and close frames
 * - Per-socket metadata attachment and clean disconnect handling
 */

import { createHash } from "node:crypto";

export const WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";
const MAX_FRAME_BYTES = 2 * 1024 * 1024; // 2 MiB guard

export function computeAcceptKey(secKey) {
  return createHash("sha1")
    .update(String(secKey).trim() + WS_GUID)
    .digest("base64");
}

/**
 * Encode an unmasked server WebSocket frame.
 * @param {number} opcode
 * @param {Buffer} payload
 * @returns {Buffer}
 */
export function encodeServerFrame(opcode, payload) {
  const len = payload.length;
  let header;
  if (len < 126) {
    header = Buffer.alloc(2);
    header[0] = 0x80 | (opcode & 0x0f);
    header[1] = len;
  } else if (len < 65536) {
    header = Buffer.alloc(4);
    header[0] = 0x80 | (opcode & 0x0f);
    header[1] = 126;
    header.writeUInt16BE(len, 2);
  } else {
    header = Buffer.alloc(10);
    header[0] = 0x80 | (opcode & 0x0f);
    header[1] = 127;
    header.writeBigUInt64BE(BigInt(len), 2);
  }
  return Buffer.concat([header, payload]);
}

export class LiteWebSocket {
  /**
   * @param {import('node:net').Socket} socket
   * @param {any} attachment
   * @param {{ onMessage?: (ws: LiteWebSocket, text: string) => void, onClose?: (ws: LiteWebSocket) => void }} handlers
   */
  constructor(socket, attachment, handlers = {}) {
    this.socket = socket;
    this.attachment = attachment;
    this.handlers = handlers;
    this.closed = false;
    this._buf = Buffer.alloc(0);
    this._fragChunks = [];
    this._fragOpcode = 0;
    const now = Date.now();
    this.lastActivityAt = now;
    this.lastPongAt = now;
    this.awaitingPong = false;

    socket.setNoDelay(true);
    socket.setTimeout(0);
    socket.setKeepAlive(true, 30000);
    socket.on("data", (chunk) => this._onData(chunk));
    socket.on("close", () => this._handleClose());
    socket.on("error", () => this._handleClose());
    socket.on("end", () => this._handleClose());
    socket.on("timeout", () => this._handleClose());
  }

  markAlive() {
    const now = Date.now();
    this.lastActivityAt = now;
    this.lastPongAt = now;
    this.awaitingPong = false;
  }

  send(text) {
    if (this.closed || this.socket.destroyed) return false;
    try {
      const payload = Buffer.from(String(text), "utf8");
      this.socket.write(encodeServerFrame(0x1, payload));
      return true;
    } catch {
      this._handleClose();
      return false;
    }
  }

  sendPing(payload = Buffer.alloc(0)) {
    if (this.closed || this.socket.destroyed) return false;
    try {
      this.awaitingPong = true;
      this.socket.write(encodeServerFrame(0x9, payload));
      return true;
    } catch {
      this._handleClose();
      return false;
    }
  }

  sendPong(payload = Buffer.alloc(0)) {
    if (this.closed || this.socket.destroyed) return;
    try {
      this.socket.write(encodeServerFrame(0xA, payload));
    } catch {
      this._handleClose();
    }
  }

  close(code = 1000, reason = "") {
    if (this.closed) return;
    this.closed = true;
    try {
      if (!this.socket.destroyed) {
        const reasonBuf = Buffer.from(String(reason || ""), "utf8");
        const payload = Buffer.alloc(2 + reasonBuf.length);
        payload.writeUInt16BE(code, 0);
        reasonBuf.copy(payload, 2);
        this.socket.end(encodeServerFrame(0x8, payload));
      }
    } catch {
      // ignore close write errors
    }
    this.handlers.onClose?.(this);
  }

  terminate() {
    this._handleClose();
  }

  _handleClose() {
    if (this.closed) return;
    this.closed = true;
    try {
      this.socket.destroy();
    } catch {
      // ignore
    }
    this.handlers.onClose?.(this);
  }

  _onData(chunk) {
    if (this.closed) return;
    this.lastActivityAt = Date.now();
    this._buf = this._buf.length === 0 ? chunk : Buffer.concat([this._buf, chunk]);
    if (this._buf.length > MAX_FRAME_BYTES * 2) {
      this.close(1009, "Message too large");
      return;
    }

    while (this._buf.length >= 2) {
      const b0 = this._buf[0];
      const b1 = this._buf[1];
      const fin = (b0 & 0x80) !== 0;
      const opcode = b0 & 0x0f;
      const masked = (b1 & 0x80) !== 0;
      let payloadLen = b1 & 0x7f;
      let offset = 2;

      if (payloadLen === 126) {
        if (this._buf.length < 4) return;
        payloadLen = this._buf.readUInt16BE(2);
        offset = 4;
      } else if (payloadLen === 127) {
        if (this._buf.length < 10) return;
        const bigLen = this._buf.readBigUInt64BE(2);
        if (bigLen > BigInt(MAX_FRAME_BYTES)) {
          this.close(1009, "Frame too large");
          return;
        }
        payloadLen = Number(bigLen);
        offset = 10;
      }

      if (payloadLen > MAX_FRAME_BYTES) {
        this.close(1009, "Frame too large");
        return;
      }

      const maskLen = masked ? 4 : 0;
      const totalLen = offset + maskLen + payloadLen;
      if (this._buf.length < totalLen) return;

      let payload;
      if (masked) {
        const mask = this._buf.subarray(offset, offset + 4);
        const raw = this._buf.subarray(offset + 4, totalLen);
        payload = Buffer.allocUnsafe(payloadLen);
        for (let i = 0; i < payloadLen; i++) {
          payload[i] = raw[i] ^ mask[i & 3];
        }
      } else {
        payload = Buffer.from(this._buf.subarray(offset, totalLen));
      }

      this._buf = this._buf.subarray(totalLen);

      if (opcode === 0x8) {
        // Close
        this.close(1000, "");
        return;
      } else if (opcode === 0x9) {
        // Ping -> Pong
        this.markAlive();
        this.sendPong(payload);
      } else if (opcode === 0xA) {
        // Pong -> mark socket alive
        this.markAlive();
        this.handlers.onPong?.(this, payload);
      } else if (opcode === 0x1 || opcode === 0x2) {
        if (fin) {
          if (opcode === 0x1) {
            this.handlers.onMessage?.(this, payload.toString("utf8"));
          }
        } else {
          this._fragOpcode = opcode;
          this._fragChunks = [payload];
        }
      } else if (opcode === 0x0) {
        if (this._fragOpcode === 0) continue;
        this._fragChunks.push(payload);
        if (fin) {
          const full = Buffer.concat(this._fragChunks);
          const origOpcode = this._fragOpcode;
          this._fragChunks = [];
          this._fragOpcode = 0;
          if (origOpcode === 0x1) {
            this.handlers.onMessage?.(this, full.toString("utf8"));
          }
        }
      }
    }
  }
}

/**
 * Complete an HTTP Upgrade request into a LiteWebSocket.
 * @param {import('node:http').IncomingMessage} req
 * @param {import('node:net').Socket} socket
 * @param {Buffer} head
 * @param {any} attachment
 * @param {{ onMessage?: (ws: LiteWebSocket, text: string) => void, onClose?: (ws: LiteWebSocket) => void }} handlers
 * @returns {LiteWebSocket | null}
 */
export function acceptNodeWebSocket(req, socket, head, attachment, handlers) {
  const secKey = req.headers["sec-websocket-key"];
  if (!secKey || typeof secKey !== "string") {
    socket.write("HTTP/1.1 400 Bad Request\r\nConnection: close\r\n\r\n");
    socket.destroy();
    return null;
  }
  const accept = computeAcceptKey(secKey);
  const respHeaders = [
    "HTTP/1.1 101 Switching Protocols",
    "Upgrade: websocket",
    "Connection: Upgrade",
    `Sec-WebSocket-Accept: ${accept}`,
    "",
    "",
  ].join("\r\n");
  socket.write(respHeaders);

  const ws = new LiteWebSocket(socket, attachment, handlers);
  if (head && head.length > 0) {
    ws._onData(head);
  }
  return ws;
}
