// SES V300, BLE stage 3: external SPI NOR flash (Winbond EF 40 13, 512 KiB) driven by bit-banging, in small steps that fit between
// BLE connection events. Pins (found earlier): CS PA5, CLK PA0, MOSI PB0, MISO PA4.
// Writes (erase / program) are only allowed with the lock opened by fl_unlock(); until stage 3b only the test area is writable.
#ifndef BLE_FLASH_H
#define BLE_FLASH_H

#include <stdint.h>
#include <stdbool.h>

#define FL_MAX_SIZE    0x80000u     // up to 512 KiB used (256 KiB -> 8 slots, 512 KiB+ -> 10 slots)
#define FL_SECTOR      4096u
#define FL_PAGE        256u
#define FL_MAX_SLOTS   10u          // maximum slide slots (1..10, fits mask bits 1..10)
#define FL_SLOT_SIZE   0x7000u      // 7 sectors (28 672 B) per slot: slot n lies at (n-1) * 0x7000
#define FL_SLOT_REC    0x6F00u      // record page at end of 7th sector (behind 27 840 B = 0x6CC0 frame)
#define FL_SLOT_BASE(n) ((uint32_t)((n) - 1u) * FL_SLOT_SIZE)

// Runtime external flash geometry (autodetected from JEDEC capacity byte in fl_start_info / fl_init)
uint32_t fl_size(void);             // 0x40000 (256 KiB) or 0x80000 (512 KiB)
uint8_t  fl_slots(void);            // 8 (256 KiB) or 10 (512 KiB+)
uint32_t fl_test_lo(void);          // first byte after the last slide slot
uint32_t fl_test_end(void);         // start of settings ping-pong sectors (= fl_cfg_a)
uint32_t fl_cfg_a(void);            // settings ping-pong sector A (fl_size - 8 KiB)
uint32_t fl_cfg_b(void);            // settings ping-pong sector B (fl_size - 4 KiB)

#define FL_SIZE        (fl_size())
#define FL_SLOTS       (fl_slots())
#define FL_TEST_LO     (fl_test_lo())
#define FL_TEST_END    (fl_test_end())
#define FL_CFG_A       (fl_cfg_a())
#define FL_CFG_B       (fl_cfg_b())
#define FL_CFG_SECTOR  FL_CFG_B     // alias for host tests

// result codes (also sent to the phone)
#define FLR_OK         0
#define FLR_BUSY_TMO   1            // BUSY did not clear in time
#define FLR_NOT_BLANK  2            // sector not all FF after the erase
#define FLR_NO_WEL     3            // write enable latch did not set after WREN
#define FLR_VERIFY     4            // read-back differs from what was programmed
#define FLR_PARAM      5            // bad address / another operation running / out of the test area
#define FLR_RUNNING    0xFF

void fl_init(void);                                  // pins & JEDEC autodetect; called at boot and on new connection
void fl_deep_prep(bool enter);                       // power-gate PA6 (Q2) OFF before EM2; wakes lazily on next flash access
void fl_set_range(uint32_t lo, uint32_t hi);         // addresses where erase/program are allowed (default: test area)
bool fl_busy(void);                                  // an operation is running
void fl_poll(void);                                  // main loop: advances the running operation when the radio leaves enough time
bool fl_start_info(void);
void fl_diag(uint32_t addr, uint8_t out[12]);                            // JEDEC id + status registers -> fl_result_t
bool fl_start_erase(uint32_t addr);                  // 4 KiB sector; busy time and status register samples are recorded
bool fl_start_program(uint32_t addr, const uint8_t *data);   // one 256 byte page (page aligned), verified by reading back
bool fl_start_scan(uint32_t addr);                   // read-only: count bytes != FF in the 4 KiB sector

typedef struct {
  uint8_t  op;            // 1 info, 2 erase, 3 program, 4 scan
  uint8_t  result;        // FLR_*
  uint32_t jedec;         // manufacturer << 16 | type << 8 | capacity
  uint8_t  sr1_first, sr1_last, sr1_wel;   // status samples: first poll after the command, last poll, SR1 right after WREN
  uint8_t  sr2, sr3;
  uint32_t busy_us;       // time from the command until BUSY cleared
  uint32_t nonff;         // scan / blank check: bytes != FF
} fl_result_t;

extern volatile fl_result_t fl_res;
extern volatile bool fl_done;                        // set when an operation finishes, cleared by the user of the result

// Read n (<= 256) bytes if the radio leaves enough time; false = try again later (or an operation is running).
bool fl_read_page(uint32_t addr, uint8_t *buf, uint32_t n);
#endif
