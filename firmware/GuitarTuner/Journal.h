#pragma once

// Readable after reconnect. A power cycle starts a different boot ID. No flash writes during motion.
constexpr uint8_t JournalCapacity = 16;
constexpr size_t JournalHeader = 15;
constexpr size_t JournalBytes = JournalHeader + 5 * JournalCapacity;
static uint32_t bootId, eventCount, completedCount;
static uint8_t journalRows[JournalCapacity][5];

void storeDword(uint8_t* out, uint32_t value) {
  for (int i = 0; i < 4; ++i) out[i] = value >> (8 * i);
}

void publishJournal() {
  uint8_t data[JournalBytes] = {1, TUNER_MOTOR};
  storeDword(data + 2, bootId);
  storeDword(data + 6, eventCount);
  storeDword(data + 10, completedCount);
  const uint8_t count = eventCount < JournalCapacity ? eventCount : JournalCapacity;
  data[14] = count;
  for (uint8_t i = 0; i < count; ++i) {
    memcpy(data + JournalHeader + 5 * i, journalRows[(eventCount - count + i) % JournalCapacity], 5);
  }
  sendJournal(data, JournalHeader + 5 * count);
}

void journalEvent(uint8_t kind, uint16_t seq, int16_t value) {
  uint8_t* row = journalRows[eventCount % JournalCapacity];
  row[0] = kind;
  row[1] = seq;
  row[2] = seq >> 8;
  row[3] = value;
  row[4] = static_cast<uint16_t>(value) >> 8;
  ++eventCount;
  if (kind == 2) ++completedCount;
  publishJournal();
}
