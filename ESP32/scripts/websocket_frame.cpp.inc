size_t webSocketSendFrame(AsyncClient *client, bool final, uint8_t opcode, bool mask, uint8_t *data, size_t len) {
  if (!client || !client->canSend()) {
    return 0;
  }
  const size_t headLen = 2 + (len > 125 ? 2 : 0) + (mask ? 4 : 0);
  if (client->space() < headLen + len) {
    return 0;
  }
  uint8_t *frame = (uint8_t *)malloc(headLen + len);
  if (!frame) {
    async_ws_log_e("Failed to allocate WebSocket frame");
    client->abort();
    return 0;
  }
  frame[0] = (opcode & 0x0F) | (final ? 0x80 : 0);
  frame[1] = (mask ? 0x80 : 0) | (len < 126 ? len : 126);
  if (len > 125) {
    frame[2] = (uint8_t)(len >> 8);
    frame[3] = (uint8_t)len;
  }
  if (mask) {
    uint8_t *key = frame + headLen - 4;
    for (size_t i = 0; i < 4; i++) {
      key[i] = rand() % 0xFF;
    }
    for (size_t i = 0; i < len; i++) {
      frame[headLen + i] = data[i] ^ key[i % 4];
    }
  } else if (len) {
    memcpy(frame + headLen, data, len);
  }
  // A failed payload-only write otherwise leaves a header in TCP and corrupts the retry.
  const size_t added = client->add((const char *)frame, headLen + len);
  free(frame);
  if (added != headLen + len) {
    if (added) {
      async_ws_log_e("Partial WebSocket frame write");
      client->abort();
    }
    return 0;
  }
  // Bytes already accepted by TCP must not be enqueued again if output is deferred.
  client->send();
  return len;
}

