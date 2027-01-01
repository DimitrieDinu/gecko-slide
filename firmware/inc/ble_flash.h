// SES V300 (Gecko Slide): external SPI NOR flash (W25X20CL 256 KiB / W25Q40 512 KiB) driven by bit-banging
// in small slices that fit between BLE connection events. Pins: CS PA5, CLK PA0, MOSI PB0, MISO PA4, PWR PA6 (Q2 active LOW).
#ifndef BLE_FLASH_H
#define BLE_FLASH_H

#include <stdint.h>
#include <stdbool.h>

#define FL_MAX_SIZE      0x80000u    // up to 512 KiB used (256 KiB = 62 data sectors, 512 KiB = 126 data sectors)
#define FL_SECTOR        4096u
#define FL_PAGE          256u
#define FL_MAX_SLOTS     31u         // maximum logical slide slots (1..31, fits uint32_t mask bits 1..31)
#define FL_MAX_DATA_SECS 126u        // max 4 KiB slide-pool sectors (512 KiB - 8 KiB settings)
#define FL_SLD_MAX_SECS  7u          // max 4 KiB sectors per slide (28,416 B payload + 256 B header)
#define FL_SLD_MAX_BYTES (FL_SLD_MAX_SECS * FL_SECTOR - FL_PAGE)  // 28,416 B (>= 27,840 B raw frame)

// SLD2 dynamic sector-pool header (Page 0 of sector_list[0], written LAST for power-loss atomicity)
// Layout (36 bytes):
//   0..3   "SLD2"
//   4      slot_id (1..31)
//   5      codec (0 = raw 27,840 B frame, 1 = GSZ1 32-line striped raw Deflate)
//   6      num_sectors (1..7)
//   7      flags (0)
//   8..11  generation (uint32 LE, >= 1; highest generation wins on boot scan)
//  12..15  stored_bytes (uint32 LE, 1 .. num_sectors*4096 - 256)
//  16..19  stored_crc (uint32 LE, CRC32 of stored payload)
//  20..23  raw_crc (uint32 LE, CRC32 of uncompressed 27,840 B frame)
//  24..30  sector_list[7] (physical 4 KiB sector indices 0..fl_data_sectors()-1; 0xFF unused)
//  31      reserved (0)
//  32..35  hdr_crc (uint32 LE, CRC32 of bytes 0..31)
#define SLD2_HDR_BYTES   36u
#define SLD_CODEC_RAW    0u
#define SLD_CODEC_GSZ1   1u

// Map a payload byte offset (0..stored_bytes-1) through a non-contiguous sector_list to a physical flash address.
static inline uint32_t sld2_payload_addr(const uint8_t sec_list[FL_SLD_MAX_SECS], uint32_t off)
{
  uint32_t abs_off = off + FL_PAGE;
  return (uint32_t)sec_list[abs_off >> 12] * FL_SECTOR + (abs_off & (FL_SECTOR - 1u));
}

// Runtime external flash geometry (autodetected from JEDEC capacity byte in fl_start_info / fl_init)
uint32_t fl_size(void);             // 0x40000 (256 KiB) or 0x80000 (512 KiB)
uint8_t  fl_data_sectors(void);     // 62 (256 KiB) or 126 (512 KiB)
uint8_t  fl_slots(void);            // FL_MAX_SLOTS (31)
uint32_t fl_test_lo(void);          // idle write-protect lower bound (= fl_cfg_a)
uint32_t fl_test_end(void);         // start of settings ping-pong sectors (= fl_cfg_a)
uint32_t fl_cfg_a(void);            // settings ping-pong sector A (fl_size - 8 KiB)
uint32_t fl_cfg_b(void);            // settings ping-pong sector B (fl_size - 4 KiB)

#define FL_SIZE          (fl_size())
#define FL_DATA_SECS     (fl_data_sectors())
#define FL_SLOTS         (fl_slots())
#define FL_TEST_LO       (fl_test_lo())
#define FL_TEST_END      (fl_test_end())
#define FL_CFG_A         (fl_cfg_a())
#define FL_CFG_B         (fl_cfg_b())
#define FL_CFG_SECTOR    FL_CFG_B

// result codes (also sent to the phone)
#define FLR_OK           0
#define FLR_BUSY_TMO     1          // BUSY did not clear in time
#define FLR_NOT_BLANK    2          // sector not all FF after the erase
#define FLR_NO_WEL       3          // write enable latch did not set after WREN
#define FLR_VERIFY       4          // read-back differs from what was programmed
#define FLR_PARAM        5          // bad address / another operation running / out of range
#define FLR_RUNNING      0xFF

void fl_init(void);                                  // pins & JEDEC autodetect; called at boot and on new connection
void fl_deep_prep(bool enter);                       // power-gate PA6 (Q2) OFF before EM2; wakes lazily on next flash access
void fl_set_range(uint32_t lo, uint32_t hi);         // addresses where erase/program are allowed
bool fl_busy(void);                                  // an operation is running
void fl_poll(void);                                  // main loop: advances the running operation when radio leaves enough time
bool fl_start_info(void);
void fl_diag(uint32_t addr, uint8_t out[12]);
bool fl_start_erase(uint32_t addr);                  // 4 KiB sector; busy time and status register samples are recorded
bool fl_start_program(uint32_t addr, const uint8_t *data);   // one 256 byte page (page aligned), verified by reading back
bool fl_start_scan(uint32_t addr);                   // read-only: count bytes != FF in the 4 KiB sector

typedef struct {
  uint8_t  op;            // 1 info, 2 erase, 3 program, 4 scan
  uint8_t  result;        // FLR_*
  uint32_t jedec;         // manufacturer << 16 | type << 8 | capacity
  uint8_t  sr1_first, sr1_last, sr1_wel;
  uint8_t  sr2, sr3;
  uint32_t busy_us;
  uint32_t nonff;
} fl_result_t;

extern volatile fl_result_t fl_res;
extern volatile bool fl_done;

// Read n (<= 256) bytes if the radio leaves enough time; false = try again later (or an operation is running).
bool fl_read_page(uint32_t addr, uint8_t *buf, uint32_t n);
#endif
