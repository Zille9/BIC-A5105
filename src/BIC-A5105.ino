/////////////////////////////////////////////////////////////////////////////////////
//                                                                                 //
//              Emulator des DDR-Bildungscomputers ROBOTRON BIC A5105              //
//              Zentraleinheit K1505 (U880D @ 3.75 MHz, 40 KB ROM, 64 KB RAM)      //
//              Video-Interface VIS: NEC uPD7220 GDC + 128 KB VRAM (640x200x16)    //
//              Diskettenstation mit 2 Laufwerken                                  //
//              Turbo An/Aus (7,5 MHz, 3,75MHz)        F8                          //
//              Hexmonitor mit Einzelschritt-Steuerung F9                          //
//              Warm+Kaltstart                         F10 - Shift+F10             //
//              umfangreiches SD-Karten-Menu BAS, SCR, BMP - Laden+Speichern,      //
//              Disk-Img:Erstellen/Einlegen/Auswerfen, Datei:Import/Export         //
//              Sound: U8253 CTC + Rauschgenerator -> GPIO 25                      //
//              für Olimex ESP32-SBC-FabGL / TTGO VGA32                            //
//                                                                                 //
/////////////////////////////////////////////////////////////////////////////////////

//#pragma GCC optimize ("O3")
#include "fabgl.h"
#include "emudevs/Z80.h"
#include "a5105_rom.h"   // const uint8_t a5105_sys_rom[40960]
#include "a5105_dse_rom.h" // 16 KB DSE K5651 Disk-ROM ("AB" ab 0x4000 in Slot 1)
#include <soc/rtc_io_reg.h>
#include <soc/sens_reg.h>

#include <Preferences.h>
Preferences a5105_prefs;

#include <SPI.h>
#include <SD.h>
#define SD_CS_PIN        13
#define SD_MOSI_PIN      12
#define SD_MISO_PIN      35   // 2 für TTGO-VGA32
#define SD_SCK_PIN       14
#define A5105_AUDIO_PIN  25

static SPIClass sdSPI(HSPI);
static bool sd_ready = false;
bool     sd_menu_active  = false;
bool     sd_menu_dirty   = false;
String   sd_files[128];
int      sd_file_count   = 0;
int      sd_menu_sel     = 0;
int      sd_menu_scroll  = 0;

bool     sd_save_prompt  = false;
String   sd_save_name    = "";
File     sd_save_file;
bool     sd_saving_active = false;
uint32_t sd_save_last_ms  = 0;
uint8_t  sd_save_mode = 0; // 0 = .BAS, 1 = .SCR, 2 = .BMP

File     autotype_file;
bool     autotype_active = false;
int      autotype_phase  = 0; // 0=NEW, 1=Text, 2=RUN

char osd_buf[84] = "";
volatile bool vram_dirty = true;

fabgl::VGA16Controller DisplayController;
fabgl::PS2Controller   PS2Controller;
fabgl::Keyboard        Keyboard;
fabgl::Z80             cpu;

// --- SPEICHER & 4-SLOT-BANKING (Port 0xA8) ---
uint8_t* a5105_ram  = nullptr; // 64 KB Haupt-RAM (Slot 3)
uint16_t* gdc_vram  = nullptr; // 128 KB Video-RAM (65536 x 16-Bit Worte für uPD7220 GDC)
uint8_t  slot_reg   = 0x00;    // Port 0xA8: Bits 0..1=Page0 (0000), 2..3=Page1 (4000), 4..5=Page2 (8000), 6..7=Page3 (C000)

// --- 8255 PPI & TASTATURMATRIX (11 Zeilen x 8 Spalten, Active-Low) ---
uint8_t  ppi_port_c = 0x00;    // Port 0xAA: Bits 0..3 = Tastaturzeile (0..10), Bit 4 = Cassette, Bit 5 = CapsLED
uint8_t  ppi_ctrl   = 0x82;    // Port 0xAB: Modus-Steuerwort
uint8_t  key_matrix[16];       // Active-Low (0xFF = keine Taste gedrückt)

// --- U8253 TIMER / SOUND (Ports 0x80..0x83) & VIS REGISTER (Ports 0x9A..0x9F) ---
uint16_t ctc_reload[3] = { 0, 0, 0 };
uint8_t  ctc_ctrl[3]   = { 0, 0, 0 };
bool     ctc_msb[3]    = { false, false, false };
uint8_t  vis_mode      = 0x00; // Port 0x9A: Grafik-/Textmodus
uint8_t  vis_color     = 0x0F; // Port 0x9B: Vorder-/Hintergrund-/Rahmenfarbe
uint8_t  vis_palette[16] = { 0, 4, 2, 6, 1, 5, 3, 7, 8, 12, 10, 14, 9, 13, 11, 15 }; // Standard-IRGB-Mapping

// Zusätzliche 64 KB RAM für Slot 1 (oben bei uint8_t* a5105_ram ergänzen):
uint8_t* a5105_ram1 = nullptr; // 64 KB RAM in Slot 1
uint8_t* a5105_ram2 = nullptr; // 64 KB RAM in Slot 2

uint8_t  vis_chargen[4096];
uint16_t vis_cg_addr = 0;

// --- SLOT 3 (64 KB RAM) & uPD765 FLOPPY-CONTROLLER FÜR SCPX 5105 ---
uint8_t* a5105_ram3      = nullptr; // 64 KB RAM in Slot 3 (für SCPX TPA & BIOS)
File     a5105_disk[2];             // 0 = Laufwerk A:, 1 = Laufwerk B:
bool     a5105_disk_ok[2] = { false, false };
String   a5105_disk_name[2] = { "KEINE", "KEINE" };
uint32_t a5105_disk_size[2] = { 0, 0 };

uint8_t  fdc_active_drv  = 0;       // 0 = A:, 1 = B:
uint8_t  fdc_cmd         = 0;
uint8_t  fdc_params[10];
int      fdc_param_idx   = 0;
int      fdc_param_need  = 0;
uint8_t  fdc_results[8];
int      fdc_res_idx     = 0;
int      fdc_res_need    = 0;
int      fdc_mode        = 0;       // 0 = Cmd/Param, 1 = Exec Read, 2 = Exec Write, 3 = Result
uint8_t  fdc_buf[1024];
int      fdc_buf_pos     = 0;
int      fdc_buf_len     = 0;
uint8_t  fdc_cur_cyl[2]  = { 0, 0 };
bool     fdc_seek_done   = false;
uint8_t  fdc_seek_st0    = 0x20;
uint32_t fdc_motor_ready_ms = 0;

bool img_del_confirm = false;
uint64_t total_z80_cycles = 0;

// --- NEC uPD7220 GDC EMULATOR (Ports 0x98 = Param/Data, 0x99 = Cmd/Status) ---
struct UPD7220 {
  uint8_t  cmd        = 0x00;
  uint8_t  params[16];
  int      param_idx  = 0;
  int      param_need = 0;

  uint8_t  fifo_out[256];
  int      fifo_r     = 0;
  int      fifo_w     = 0;

  uint8_t  pram[16];        // Parameter-RAM (0x70..0x7F -> Startadressen & Muster)
  uint32_t ead        = 0;  // Execute Word Address (18-Bit Wortadresse im 128-KB-VRAM)
  uint16_t dad        = 0x0001; // Dot Address Mask (16-Bit Bitmaske innerhalb eines 16-Bit-Wortes)
  uint16_t mask       = 0xFFFF; // Schreibmaske
  uint8_t  pitch      = 40; // Worte pro Bildschirmzeile (40 Worte = 640 Pixel)
  uint8_t  mod        = 0;  // Schreibmodus: 0=Replace, 1=Complement (XOR), 2=Reset (AND ~), 3=Set (OR)
  bool     display_on = true;

  bool     cursor_on  = true;
  uint32_t cursor_hide_until_ms = 0;
  // Vektor-Zeichenparameter (VECTW)
  uint8_t  fig_type   = 0;
  uint8_t  dir        = 0;
  uint16_t dc         = 0;
  int16_t  d          = 0;
  int16_t  d2         = 0;
  int16_t  d1         = 0;
  uint16_t dm         = 0;
} gdc;

bool     turbo_mode     = false;
bool     hex_mon_active = false;
bool     hex_mon_dirty  = false;
uint16_t hex_mon_addr   = 0x0000;
uint8_t hex_mon_view    = 0;
uint32_t osd_until_ms   = 0;
const char* osd_text    = "";

// Standard-16-Farben-Palette von FabGL VGA16 (BGR-Reihenfolge für BMP)
const uint8_t pal_bgr[16][3] = {
  {   0,   0,   0 }, //  0: Schwarz
  {   0,   0, 170 }, //  1: Dunkelrot
  {   0, 170,   0 }, //  2: Dunkelgrün
  {   0, 170, 170 }, //  3: Ocker / Braun
  { 170,   0,   0 }, //  4: Dunkelblau
  { 170,   0, 170 }, //  5: Dunkelmagenta
  { 170, 170,   0 }, //  6: Dunkelcyan
  { 170, 170, 170 }, //  7: Hellgrau
  {  85,  85,  85 }, //  8: Dunkelgrau
  {  85,  85, 255 }, //  9: Hellrot
  {  85, 255,  85 }, // 10: Hellgrün
  {  85, 255, 255 }, // 11: Hellgelb
  { 255,  85,  85 }, // 12: Hellblau
  { 255,  85, 255 }, // 13: Hellmagenta
  { 255, 255,  85 }, // 14: Hellcyan
  { 255, 255, 255 }  // 15: Weiß
};

bool cpm_ws_arrows = false; // F7: Pfeiltasten für CP/M-Com

// --- IMAGE-EXPLORER & EXPORT (aus LW A: nach /A5105/ auf SD-Karte) ---
bool     img_view_active = false;
char     img_cpm_names[64][11]; // Rohe 11-Byte CP/M-Namen (8.3)
String   img_disp_names[64];    // Formatierte Anzeige inkl. Größe
int      img_file_count  = 0;
int      img_menu_sel    = 0;
int      img_menu_scroll = 0;

// --- SOUNDCHIP DES BIC A5105 (3 Tonkanäle + Rauschgenerator + Hüllkurve -> GPIO 25 DAC) ---
uint8_t  psg_reg[16]     = { 0 };
uint8_t  psg_reg_sel     = 0;
hw_timer_t* psg_timer    = nullptr;

// Synthese-Zustand (läuft im 22.050-Hz-Timer-Interrupt)
volatile uint32_t psg_cnt[3]     = { 0, 0, 0 };
volatile uint8_t  psg_out_bit[3] = { 0, 0, 0 };
volatile uint32_t psg_noise_cnt  = 0;
volatile uint32_t psg_lfsr       = 0x1FFFF; // 17-Bit Rausch-Schieberegister
volatile uint32_t psg_env_cnt    = 0;
volatile uint8_t  psg_env_step   = 0;       // 0..31 innerhalb eines Halbzyklus
volatile uint8_t  psg_env_vol    = 15;
volatile bool     psg_env_hold   = false;
volatile bool     psg_env_alt    = false;
volatile bool     psg_env_att    = false;

// Logarithmische Lautstärketabelle (wie im echten AY-3-8910 / VIS-Soundchip, 0..15 -> 0..80 pro Kanal)
const uint8_t psg_vol_table[16] = {
  0, 1, 2, 3, 4, 6, 8, 11, 15, 20, 27, 36, 48, 62, 74, 84
};


// --- 2. SCHLANKE HARDWARE-TASTATURMATRIX (für F-Tasten, ALT, CTRL+C & Spiele) ---
void updateA5105KeyMatrix(fabgl::VirtualKey vk, int ascii, bool down) {
  int row = -1, bit = -1;
  bool force_shift = false;
  bool no_shift    = false;

  // In updateA5105KeyMatrix() direkt am Anfang (vor switch (vk)) einfügen:
  if (cpm_ws_arrows) {
    int target_row = -1, target_bit = -1;
    if      (vk == fabgl::VK_UP)       {
      target_row = 4;  // CTRL+K (Hoch)
      target_bit = 0;
    }
    else if (vk == fabgl::VK_DOWN)     {
      target_row = 3;  // CTRL+J (Runter)
      target_bit = 7;
    }
    else if (vk == fabgl::VK_LEFT)     {
      target_row = 3;  // CTRL+H (Links)
      target_bit = 5;
    }
    else if (vk == fabgl::VK_RIGHT)    {
      target_row = 3;  // CTRL+I (Rechts)
      target_bit = 6;
    }
    else if (vk == fabgl::VK_PAGEDOWN)   {
      target_row = 4;  // CTRL+R (PageDown)
      target_bit = 7;
    }
    else if (vk == fabgl::VK_PAGEUP) {
      target_row = 3;  // CTRL+H (PageUp)
      target_bit = 5;
    }
    else if (vk == fabgl::VK_END)      {
      target_row = 5;  // CTRL+Z (End)
      target_bit = 7;
    }
    else if (vk == fabgl::VK_HOME)     {
      target_row = 4;  // CTRL+Q (Pos1 / Home)
      target_bit = 6;
    }

    if (target_row >= 0) {
      if (down) {
        key_matrix[6] &= ~(1 << 2); // CTRL drücken
        key_matrix[target_row] &= ~(1 << target_bit);
      } else {
        key_matrix[target_row] |= (1 << target_bit);
        key_matrix[6] |= (1 << 2);  // CTRL loslassen
      }
      return;
    }
  }


  switch (vk) {
    case fabgl::VK_LSHIFT:
    case fabgl::VK_RSHIFT:    row = 6; bit = 0; break; // SHIFT
    case fabgl::VK_ESCAPE:    row = 6; bit = 1; break; // ESC
    case fabgl::VK_LCTRL:
    case fabgl::VK_RCTRL:     row = 6; bit = 2; break; // CTRL
    case fabgl::VK_LALT:      row = 6; bit = 3; break; // GRAPH
    case fabgl::VK_CAPSLOCK:  row = 6; bit = 4; break; // CAPS LOCK
    case fabgl::VK_F6:
    case fabgl::VK_PAUSE:
      if (down) {
        key_matrix[6] &= ~(1 << 2); // CTRL drücken
        key_matrix[3] &= ~(1 << 0); // C drücken -> Break / Warmstart (0x03)
      } else {
        memset(key_matrix, 0xFF, sizeof(key_matrix));
      }
      return;
    case fabgl::VK_F5:        row = 6; bit = 5; break; // PF5 -> run
    case fabgl::VK_F4:        row = 6; bit = 6; break; // PF4 -> list
    case fabgl::VK_F3:        row = 6; bit = 7; break; // PF3 -> load"

    case fabgl::VK_F2:        row = 7; bit = 0; break; // PF2 -> auto
    case fabgl::VK_F1:        row = 7; bit = 1; break; // PF1 -> screen
    case fabgl::VK_RALT:      row = 7; bit = 4; break; // ALT (Zeichensatz 1/2)
    case fabgl::VK_BACKSPACE: row = 8; bit = 4; break; // Backspace
    case fabgl::VK_DELETE:    row = 8; bit = 3; break; // DEL
    case fabgl::VK_INSERT:    row = 8; bit = 2; break; // INS MODE
    case fabgl::VK_RETURN:
    case fabgl::VK_KP_ENTER:  row = 7; bit = 7; break; // ENTER

    case fabgl::VK_SPACE:     row = 8; bit = 0; break; // SPACE
    case fabgl::VK_HOME:      row = 8; bit = 1; break; // HOME
    case fabgl::VK_LEFT:      row = 8; bit = 4; break; // Cursor links
    case fabgl::VK_UP:        row = 8; bit = 5; break; // Cursor hoch
    case fabgl::VK_DOWN:      row = 8; bit = 6; break; // Cursor runter
    case fabgl::VK_RIGHT:     row = 8; bit = 7; break; // Cursor rechts
    default: break;
  }

  if (row < 0 && ascii > 0) {
    switch (ascii) {
      case '0':  row = 0; bit = 0; no_shift = true; break;
      case '1':  row = 0; bit = 1; no_shift = true; break;
      case '2':  row = 0; bit = 2; no_shift = true; break;
      case '3':  row = 0; bit = 3; no_shift = true; break;
      case '4':  row = 0; bit = 4; no_shift = true; break;
      case '5':  row = 0; bit = 5; no_shift = true; break;
      case '6':  row = 0; bit = 6; no_shift = true; break;
      case '7':  row = 0; bit = 7; no_shift = true; break;
      case '=':  row = 0; bit = 0; force_shift = true; break;
      case '!':  row = 0; bit = 1; force_shift = true; break;
      case '"':  row = 0; bit = 2; force_shift = true; break;
      case '\\': row = 0; bit = 3; force_shift = true; break;
      case '$':  row = 0; bit = 4; force_shift = true; break;
      case '%':  row = 0; bit = 5; force_shift = true; break;
      case '&':  row = 0; bit = 6; force_shift = true; break;
      case '/':  row = 0; bit = 7; force_shift = true; break;

      case '8':  row = 1; bit = 0; no_shift = true; break;
      case '9':  row = 1; bit = 1; no_shift = true; break;
      case '<':  row = 1; bit = 2; no_shift = true; break;
      case '+':  row = 1; bit = 3; no_shift = true; break;
      case 0xF6: row = 1; bit = 4; no_shift = true; break; // ö
      case 0xE4: row = 1; bit = 5; no_shift = true; break; // ä
      case 0xFC: row = 1; bit = 6; no_shift = true; break; // ü
      case '#':  row = 1; bit = 7; no_shift = true; break;
      case '(':  row = 1; bit = 0; force_shift = true; break;
      case ')':  row = 1; bit = 1; force_shift = true; break;
      case '>':  row = 1; bit = 2; force_shift = true; break;
      case '*':  row = 1; bit = 3; force_shift = true; break;
      case 0xD6: row = 1; bit = 4; force_shift = true; break; // Ö
      case 0xC4: row = 1; bit = 5; force_shift = true; break; // Ä
      case 0xDC: row = 1; bit = 6; force_shift = true; break; // Ü
      case '^':  row = 1; bit = 7; force_shift = true; break;

      case '\'': row = 2; bit = 0; no_shift = true; break;
      case '?':  row = 2; bit = 1; no_shift = true; break;
      case ',':  row = 2; bit = 2; no_shift = true; break;
      case '.':  row = 2; bit = 3; no_shift = true; break;
      case '-':  row = 2; bit = 4; no_shift = true; break;
      case 'a':  row = 2; bit = 6; no_shift = true; break;
      case 'b':  row = 2; bit = 7; no_shift = true; break;
      case '`':  row = 2; bit = 0; force_shift = true; break;
      case 0xDF: row = 2; bit = 1; force_shift = true; break; // ß
      case ';':  row = 2; bit = 2; force_shift = true; break;
      case ':':  row = 2; bit = 3; force_shift = true; break;
      case '_':  row = 2; bit = 4; force_shift = true; break;
      case 'A':  row = 2; bit = 6; force_shift = true; break;
      case 'B':  row = 2; bit = 7; force_shift = true; break;

      default:
        if (ascii >= 1 && ascii <= 26) {
          int idx = (ascii - 1) + 22;
          row = idx / 8;
          bit = idx % 8;
        } else if (ascii >= 'c' && ascii <= 'z') {
          int idx = (ascii - 'a') + 22;
          row = idx / 8;
          bit = idx % 8;
          no_shift = true;
        } else if (ascii >= 'C' && ascii <= 'Z') {
          int idx = (ascii - 'A') + 22;
          row = idx / 8;
          bit = idx % 8;
          force_shift = true;
        }
        break;
    }
  }

  if (row >= 0 && row < 11 && bit >= 0 && bit < 8) {
    if (down) {
      if (force_shift)   key_matrix[6] &= ~(1 << 0);
      else if (no_shift) key_matrix[6] |=  (1 << 0);
      key_matrix[row] &= ~(1 << bit);
    } else {
      key_matrix[row] |= (1 << bit);
      if (force_shift)   key_matrix[6] |=  (1 << 0);
    }
  }
}

/*
  // --- A5105 TASTATURMATRIX-ZUORDNUNG (11 Zeilen x 8 Spalten) ---
  void updateA5105KeyMatrix(fabgl::VirtualKey vk, int ascii, bool down) {
  int row = -1, bit = -1;
  bool force_shift = false;
  bool no_shift    = false;

  // 1. Steuer- & Funktionstasten (Reihen 6, 7, 8 der A5105-Matrix)
  switch (vk) {
    case fabgl::VK_LSHIFT:
    case fabgl::VK_RSHIFT:    row = 6; bit = 0; break; // Bit 0 = SHIFT
    case fabgl::VK_ESCAPE:    row = 6; bit = 1; break; // Bit 1 = ESC (0x1B)
    case fabgl::VK_LCTRL:
    case fabgl::VK_RCTRL:     row = 6; bit = 2; break; // Bit 2 = CTRL (3x RRCA -> Carry!)
    case fabgl::VK_LALT:      row = 6; bit = 3; break; // Bit 3 = GRAPH
    case fabgl::VK_CAPSLOCK:  row = 6; bit = 4; break; // Bit 4 = CAPS LOCK
    case fabgl::VK_F6:
    case fabgl::VK_PAUSE:
      if (down) {
        key_matrix[6] &= ~(1 << 2); // Bit 2 = CTRL drücken!
        key_matrix[3] &= ~(1 << 0); // C drücken -> Break / Warmstart (0x03)!
      } else {
        memset(key_matrix, 0xFF, sizeof(key_matrix));
      }
      return;
    case fabgl::VK_F5:        row = 6; bit = 5; break; // PF5 -> run
    case fabgl::VK_F4:        row = 6; bit = 6; break; // PF4 -> list
    case fabgl::VK_F3:        row = 6; bit = 7; break; // PF3 -> load"

    case fabgl::VK_F2:        row = 7; bit = 0; break; // PF2 -> auto
    case fabgl::VK_F1:        row = 7; bit = 1; break; // PF1 -> screen
    case fabgl::VK_RALT:      row = 7; bit = 4; break; // ALT
    case fabgl::VK_BACKSPACE: row = 8; bit = 4; break; // Backspace
    case fabgl::VK_DELETE:    row = 8; bit = 3; break; // DEL / BS
    case fabgl::VK_INSERT:    row = 8; bit = 2; break; // INS MODE
    case fabgl::VK_RETURN:
    case fabgl::VK_KP_ENTER:  row = 7; bit = 7; break; // ENTER

    case fabgl::VK_SPACE:     row = 8; bit = 0; break; // SPACE
    case fabgl::VK_HOME:      row = 8; bit = 1; break; // HOME
    case fabgl::VK_LEFT:      row = 8; bit = 4; break; // Cursor links
    case fabgl::VK_UP:        row = 8; bit = 5; break; // Cursor hoch
    case fabgl::VK_DOWN:      row = 8; bit = 6; break; // Cursor runter
    case fabgl::VK_RIGHT:     row = 8; bit = 7; break; // Cursor rechts
    default: break;
  }

  // 2. Exakte A5105-Zeichentabelle aus ROM 0x0620..0x067F (Reihen 0..5)
  if (row < 0 && ascii > 0) {
    switch (ascii) {
      // --- Reihe 0 (ungeschiftet: 0..7 | mit SHIFT: = ! " \ $ % & /) ---
      case '0': row = 0; bit = 0; no_shift = true; break;
      case '1': row = 0; bit = 1; no_shift = true; break;
      case '2': row = 0; bit = 2; no_shift = true; break;
      case '3': row = 0; bit = 3; no_shift = true; break;
      case '4': row = 0; bit = 4; no_shift = true; break;
      case '5': row = 0; bit = 5; no_shift = true; break;
      case '6': row = 0; bit = 6; no_shift = true; break;
      case '7': row = 0; bit = 7; no_shift = true; break;

      case '=':  row = 0; bit = 0; force_shift = true; break;
      case '!':  row = 0; bit = 1; force_shift = true; break;
      case '"':  row = 0; bit = 2; force_shift = true; break;
      case '\\': row = 0; bit = 3; force_shift = true; break;
      case '$':  row = 0; bit = 4; force_shift = true; break;
      case '%':  row = 0; bit = 5; force_shift = true; break;
      case '&':  row = 0; bit = 6; force_shift = true; break;
      case '/':  row = 0; bit = 7; force_shift = true; break;

      // --- Reihe 1 (ungeschiftet: 8 9 < + ö ä ü # | mit SHIFT: ( ) > * Ö Ä Ü ^) ---
      case '8':    row = 1; bit = 0; no_shift = true; break;
      case '9':    row = 1; bit = 1; no_shift = true; break;
      case '<':    row = 1; bit = 2; no_shift = true; break;
      case '+':    row = 1; bit = 3; no_shift = true; break;
      case 0xF6:   row = 1; bit = 4; no_shift = true; break; // ö (Latin-1 0xF6)
      case 0xE4:   row = 1; bit = 5; no_shift = true; break; // ä (Latin-1 0xE4)
      case 0xFC:   row = 1; bit = 6; no_shift = true; break; // ü (Latin-1 0xFC)
      case '#':    row = 1; bit = 7; no_shift = true; break;

      case '(':    row = 1; bit = 0; force_shift = true; break;
      case ')':    row = 1; bit = 1; force_shift = true; break;
      case '>':    row = 1; bit = 2; force_shift = true; break;
      case '*':    row = 1; bit = 3; force_shift = true; break;
      case 0xD6:   row = 1; bit = 4; force_shift = true; break; // Ö (Latin-1 0xD6)
      case 0xC4:   row = 1; bit = 5; force_shift = true; break; // Ä (Latin-1 0xC4)
      case 0xDC:   row = 1; bit = 6; force_shift = true; break; // Ü (Latin-1 0xDC)
      case '^':    row = 1; bit = 7; force_shift = true; break;

      // --- Reihe 2 (ungeschiftet: ' ? , . - a b | mit SHIFT: ` ß ; : _ A B) ---
      case '\'':   row = 2; bit = 0; no_shift = true; break;
      case '?':    row = 2; bit = 1; no_shift = true; break;
      case ',':    row = 2; bit = 2; no_shift = true; break;
      case '.':    row = 2; bit = 3; no_shift = true; break;
      case '-':    row = 2; bit = 4; no_shift = true; break;
      case 'a':    row = 2; bit = 6; no_shift = true; break;
      case 'b':    row = 2; bit = 7; no_shift = true; break;

      case '`':    row = 2; bit = 0; force_shift = true; break;
      case 0xDF:   row = 2; bit = 1; force_shift = true; break; // ß (Latin-1 0xDF)
      case ';':    row = 2; bit = 2; force_shift = true; break;
      case ':':    row = 2; bit = 3; force_shift = true; break;
      case '_':    row = 2; bit = 4; force_shift = true; break;
      case 'A':    row = 2; bit = 6; force_shift = true; break;
      case 'B':    row = 2; bit = 7; force_shift = true; break;

      // --- Reihe 3..5: Buchstaben c..z / C..Z ---
      default:
        if (ascii >= 1 && ascii <= 26) {
          int idx = (ascii - 1) + 22; // CTRL+A (1) -> a=22 .. CTRL+Z (26) -> z=47
          row = idx / 8;
          bit = idx % 8;
        } else if (ascii >= 'c' && ascii <= 'z') {
          int idx = (ascii - 'a') + 22; // a=22 (Row 2 Bit 6) .. z=47 (Row 5 Bit 7)
          row = idx / 8;
          bit = idx % 8;
          no_shift = true;
        } else if (ascii >= 'C' && ascii <= 'Z') {
          int idx = (ascii - 'A') + 22;
          row = idx / 8;
          bit = idx % 8;
          force_shift = true;
        }
        break;
    }
  }

  if (row >= 0 && row < 11 && bit >= 0 && bit < 8) {
    if (down) {
      if (force_shift)   key_matrix[6] &= ~(1 << 0);
      else if (no_shift) key_matrix[6] |=  (1 << 0);
      key_matrix[row] &= ~(1 << bit);
    } else {
      key_matrix[row] |= (1 << bit);
      if (force_shift)   key_matrix[6] |=  (1 << 0);
    }
  }
  }
*/
// ############### OSD-Anzeige ###################################
void showA5105OSD(const char* msg, uint32_t duration_ms = 2500) {
  snprintf(osd_buf, sizeof(osd_buf), " %s ", msg);
  osd_text     = osd_buf;
  osd_until_ms = millis() + duration_ms;
}


void resetA5105Envelope() {
  uint8_t shape = psg_reg[13] & 0x0F;
  psg_env_cnt  = 0;
  psg_env_step = 0;
  psg_env_hold = false;
  // Laut Handbuch S. 8: Bit 2 = Attack (1 = ansteigend /, 0 = abklingend \)
  psg_env_att  = (shape & 0x04) != 0;
  psg_env_alt  = (shape & 0x02) != 0;
  psg_env_vol  = psg_env_att ? 0 : 15;
}

void IRAM_ATTR onA5105AudioTimer() {
  // Mastertakt FT = 3.750.000 Hz, Teiler = 32 -> Basis-Takt = 117.187,5 Hz
  // Bei 22.050 Hz Abtastrate entspricht 1 Sample = 5,3146 Basis-Takten (in Festkomma 16.16: 348300)
  //const uint32_t STEP_FP16 = 348300UL; // (117187.5 / 22050.0) * 65536
  const uint32_t STEP_FP16 = 696600UL; // (117187.5 / 11111.1) * 65536

  // 1. Drei Tonkanäle (A, B, C)
  for (int ch = 0; ch < 3; ch++) {
    uint16_t period = psg_reg[ch * 2] | ((uint16_t)(psg_reg[ch * 2 + 1] & 0x0F) << 8);
    if (period == 0) period = 1;
    uint32_t limit = (uint32_t)period << 16;
    psg_cnt[ch] += STEP_FP16;
    while (psg_cnt[ch] >= limit) {
      psg_cnt[ch] -= limit;
      psg_out_bit[ch] ^= 1;
    }
  }

  // 2. Rauschgenerator (Register 6: 0..31)
  uint8_t n_per = psg_reg[6] & 0x1F;
  if (n_per == 0) n_per = 1;
  uint32_t n_limit = (uint32_t)n_per << 16;
  psg_noise_cnt += STEP_FP16;
  while (psg_noise_cnt >= n_limit) {
    psg_noise_cnt -= n_limit;
    uint32_t bit0 = (psg_lfsr ^ (psg_lfsr >> 3)) & 1;
    psg_lfsr = (psg_lfsr >> 1) | (bit0 << 16);
  }
  uint8_t noise_bit = psg_lfsr & 1;

  // 3. Hüllkurvengenerator (Register 11/12 = Periode, Register 13 = Form 0..15)
  uint16_t env_per = psg_reg[11] | ((uint16_t)psg_reg[12] << 8);
  if (env_per == 0) env_per = 1;
  uint32_t env_limit = (uint32_t)env_per << 16;
  psg_env_cnt += STEP_FP16;
  while (psg_env_cnt >= env_limit) {
    psg_env_cnt -= env_limit;
    if (!psg_env_hold) {
      psg_env_step++;
      if (psg_env_step >= 16) {
        psg_env_step = 0;
        uint8_t shape = psg_reg[13] & 0x0F;
        // Continue-Bit (Bit 3): 0 = nach einem Durchlauf stoppen & auf 0 gehen (Formen 0..7)
        if ((shape & 0x08) == 0) {
          psg_env_hold = true;
          psg_env_vol  = 0;
        } else {
          // Hold-Bit (Bit 0): 1 = nach einem Durchlauf auf Endwert stehen bleiben (Formen 9, 11, 13, 15)
          if (shape & 0x01) {
            psg_env_hold = true;
            psg_env_vol  = (psg_env_att ^ psg_env_alt) ? 15 : 0;
          } else if (psg_env_alt) {
            // Alternate-Bit (Bit 1): Richtung umkehren (Formen 10, 14)
            psg_env_att = !psg_env_att;
          }
        }
      }
      if (!psg_env_hold) {
        psg_env_vol = psg_env_att ? psg_env_step : (15 - psg_env_step);
      }
    }
  }

  // 4. Mixer (Register 7: Active-High! Bits 0..2 = Ton A/B/C, Bits 3..5 = Rauschen A/B/C)
  uint8_t mixer = psg_reg[7];
  uint16_t mix_sum = 0;

  for (int ch = 0; ch < 3; ch++) {
    bool tone_en  = (mixer & (1 << ch)) != 0;
    bool noise_en = (mixer & (1 << (ch + 3))) != 0;

    // Wenn weder Ton noch Rauschen aktiv ist -> Kanal stumm
    if (!tone_en && !noise_en) continue;

    // Signal kombiniert (Active-High: Ausgang 1, wenn aktives Signal high ist)
    uint8_t sig = 0;
    if (tone_en  && psg_out_bit[ch]) sig = 1;
    if (noise_en && noise_bit)       sig = 1;

    if (sig) {
      uint8_t vol_reg = psg_reg[8 + ch];
      uint8_t vol = (vol_reg & 0x10) ? psg_env_vol : (vol_reg & 0x0F);
      mix_sum += psg_vol_table[vol];
    }
  }

  // Über den eingebauten 8-Bit-DAC auf GPIO 25 ausgeben (0..252)
  //dacWrite(A5105_AUDIO_PIN, (uint8_t)mix_sum);
  // Direkter 8-Bit-DAC-Registerzugriff auf GPIO 25 (DAC1) ohne Mutex-Bremse:
  SET_PERI_REG_BITS(RTC_IO_PAD_DAC1_REG, RTC_IO_PDAC1_DAC, (uint8_t)mix_sum, RTC_IO_PDAC1_DAC_S);
}

void initA5105Audio() {
  dacWrite(A5105_AUDIO_PIN, 0); // Initialisiert den DAC-Pin einmalig sauber
  psg_timer = timerBegin(0, 80, true);
  timerAttachInterrupt(psg_timer, &onA5105AudioTimer, true);
  timerAlarmWrite(psg_timer, 90, true); // 90 us = ~11.111 Hz (braucht < 0.3% CPU!)
  timerAlarmEnable(psg_timer);
}

bool mountA5105Disk(uint8_t drv, const String & filename, bool show_osd = true) {
  if (drv > 1 || !sd_ready) return false;
  String path = filename.startsWith("/") ? filename : ("/A5105/" + filename);
  if (!SD.exists(path)) return false;

  if (a5105_disk_ok[drv]) {
    a5105_disk[drv].close();
    a5105_disk_ok[drv] = false;
  }

  File f = SD.open(path, "r+");
  if (!f) return false;

  a5105_disk[drv]      = f;
  a5105_disk_ok[drv]   = true;
  a5105_disk_size[drv] = (uint32_t)f.size();
  int slash = filename.lastIndexOf('/');
  a5105_disk_name[drv] = (slash >= 0) ? filename.substring(slash + 1) : filename;
  saveA5105DriveConfig();

  if (show_osd) {
    char msg[64];
    snprintf(msg, sizeof(msg), "Floppy %c: %s (%u KB)",
             drv == 0 ? 'A' : 'B', a5105_disk_name[drv].c_str(), (unsigned)(a5105_disk_size[drv] / 1024));
    showA5105OSD(msg);
  }
  Serial.printf("MOUNT %s -> ok=%d size=%u\n", path.c_str(), (int)a5105_disk_ok[drv], (unsigned)a5105_disk_size[drv]);
  return true;
}

void saveA5105DriveConfig() {
  a5105_prefs.begin("a5105", false);
  a5105_prefs.putString("drvA", a5105_disk_ok[0] ? a5105_disk_name[0] : "");
  a5105_prefs.putString("drvB", a5105_disk_ok[1] ? a5105_disk_name[1] : "");
  a5105_prefs.end();
}

void restoreA5105DriveConfig() {
  a5105_prefs.begin("a5105", true);
  // Standard beim allerersten Start: "BIC_SYS.img" in A:, B: leer
  String drvA = a5105_prefs.getString("drvA", "BIC_SYS.img");
  String drvB = a5105_prefs.getString("drvB", "");
  a5105_prefs.end();

  if (drvA.length() > 0) mountA5105Disk(0, drvA, false);
  if (drvB.length() > 0) mountA5105Disk(1, drvB, false);
}


void ejectA5105Disk(uint8_t drv, bool show_osd = true) {
  if (drv > 1) return;
  if (a5105_disk_ok[drv]) {
    a5105_disk[drv].flush();
    a5105_disk[drv].close();
    a5105_disk_ok[drv] = false;
  }
  a5105_disk_name[drv] = "KEINE";
  a5105_disk_size[drv] = 0;
  saveA5105DriveConfig();

  if (show_osd) {
    char msg[48];
    snprintf(msg, sizeof(msg), "Floppy %c: ausgeworfen (Leer)", drv == 0 ? 'A' : 'B');
    showA5105OSD(msg);
  }
}


void scanA5105ImageFiles() {
  img_file_count  = 0;
  img_menu_sel    = 0;
  img_menu_scroll = 0;
  if (!a5105_disk_ok[0] || a5105_disk_size[0] < 780000UL) return;

  const uint32_t DIR_OFFSET = 0x5000;
  uint8_t* dir = (uint8_t*)malloc(4096);
  if (!dir) return;

  a5105_disk[0].seek(DIR_OFFSET);
  a5105_disk[0].read(dir, 4096);

  for (int e = 0; e < 128 && img_file_count < 64; e++) {
    uint8_t* ent = &dir[e * 32];
    if (ent[0] > 0x0F) continue; // Gelöscht (0xE5) oder ungültig

    // 7. Bit (R/O- und SYS-Flags in t1..t3) bereinigen
    char clean[11];
    for (int i = 0; i < 11; i++) clean[i] = ent[1 + i] & 0x7F;

    // Prüfen, ob Datei schon über einen vorherigen Extent erfasst wurde
    bool exists = false;
    for (int k = 0; k < img_file_count; k++) {
      if (memcmp(img_cpm_names[k], clean, 11) == 0) {
        exists = true;
        break;
      }
    }
    if (exists) continue;

    // Gesamtgröße über alle Extents der Datei summieren
    uint32_t total_recs = 0;
    for (int e2 = 0; e2 < 128; e2++) {
      uint8_t* ent2 = &dir[e2 * 32];
      if (ent2[0] <= 0x0F) {
        char c2[11];
        for (int i = 0; i < 11; i++) c2[i] = ent2[1 + i] & 0x7F;
        if (memcmp(c2, clean, 11) == 0) {
          uint8_t ex_num = (ent2[12] & 0x1F) | ((ent2[14] & 0x3F) << 5);
          uint32_t recs  = (uint32_t)ex_num * 128 + ent2[15];
          if (recs > total_recs) total_recs = recs;
        }
      }
    }

    memcpy(img_cpm_names[img_file_count], clean, 11);

    String fn = "";
    for (int i = 0; i < 8 && clean[i] != ' '; i++) fn += clean[i];
    String ext = "";
    for (int i = 8; i < 11 && clean[i] != ' '; i++) ext += clean[i];
    if (ext.length() > 0) fn += "." + ext;

    char line[72];
    snprintf(line, sizeof(line), "%-14s (%u KB)", fn.c_str(), (unsigned)((total_recs * 128 + 1023) / 1024));
    img_disp_names[img_file_count] = String(line);
    img_file_count++;
  }
  free(dir);
}


bool exportFileFromA5105Image(int idx) {
  if (!sd_ready || !a5105_disk_ok[0] || idx < 0 || idx >= img_file_count) return false;

  const char* target_name = img_cpm_names[idx];
  String fn = "";
  for (int i = 0; i < 8 && target_name[i] != ' '; i++) fn += target_name[i];
  String ext = "";
  for (int i = 8; i < 11 && target_name[i] != ' '; i++) ext += target_name[i];
  if (ext.length() > 0) fn += "." + ext;

  String dst_path = "/A5105/" + fn;
  if (SD.exists(dst_path)) SD.remove(dst_path);

  File dst = SD.open(dst_path, FILE_WRITE);
  if (!dst) {
    showA5105OSD("FEHLER: Konnte SD-Datei nicht erstellen!");
    return false;
  }

  const uint32_t DIR_OFFSET = 0x5000;
  const uint32_t BLK_SIZE   = 2048;
  uint8_t* dir = (uint8_t*)malloc(4096);
  uint8_t* blk_buf = (uint8_t*)malloc(BLK_SIZE);
  if (!dir || !blk_buf) {
    if (dir) free(dir);
    if (blk_buf) free(blk_buf);
    dst.close();
    return false;
  }

  a5105_disk[0].seek(DIR_OFFSET);
  a5105_disk[0].read(dir, 4096);

  // Extents in aufsteigender Reihenfolge (0, 1, 2...) auslesen
  uint32_t bytes_written = 0;
  for (int target_ex = 0; target_ex < 64; target_ex++) {
    bool found_ex = false;
    for (int e = 0; e < 128; e++) {
      uint8_t* ent = &dir[e * 32];
      if (ent[0] > 0x0F) continue;
      char clean[11];
      for (int i = 0; i < 11; i++) clean[i] = ent[1 + i] & 0x7F;
      uint8_t ex_num = (ent[12] & 0x1F) | ((ent[14] & 0x3F) << 5);

      if (memcmp(clean, target_name, 11) == 0 && ex_num == target_ex) {
        found_ex = true;
        uint32_t ex_bytes = (uint32_t)ent[15] * 128;
        uint32_t written_in_ex = 0;

        for (int b = 0; b < 8 && written_in_ex < ex_bytes; b++) {
          uint16_t blk = ent[16 + b * 2] | ((uint16_t)ent[16 + b * 2 + 1] << 8);
          if (blk < 2 || blk >= 390) break;

          a5105_disk[0].seek(DIR_OFFSET + (uint32_t)blk * BLK_SIZE);
          a5105_disk[0].read(blk_buf, BLK_SIZE);

          uint32_t chunk = ex_bytes - written_in_ex;
          if (chunk > BLK_SIZE) chunk = BLK_SIZE;
          dst.write(blk_buf, chunk);
          written_in_ex += chunk;
          bytes_written += chunk;
        }
        break;
      }
    }
    if (!found_ex) break;
  }

  free(blk_buf);
  free(dir);
  dst.close();

  char msg[64];
  snprintf(msg, sizeof(msg), "Exportiert: /A5105/%s (%u B)", fn.c_str(), (unsigned)bytes_written);
  showA5105OSD(msg);
  return true;
}


bool importFileToA5105Image(const String& filename) {
  if (!sd_ready || !a5105_disk_ok[0]) {
    showA5105OSD("FEHLER: Kein Image in LW A: eingelegt!");
    return false;
  }
  if (a5105_disk_size[0] < 780000UL) {
    showA5105OSD("FEHLER: Nur 800-KB-Images unterstuetzt!");
    return false;
  }

  String src_path = "/A5105/" + filename;
  File src = SD.open(src_path, FILE_READ);
  if (!src) return false;

  uint32_t fsize = src.size();
  if (fsize == 0 || fsize > 655360UL) {
    src.close();
    showA5105OSD("FEHLER: Datei leer oder > 640 KB!");
    return false;
  }

  // 1. Dateinamen in 8.3-CP/M-Format (Großbuchstaben, mit Leerzeichen aufgefüllt) wandeln
  char cpm_name[11];
  memset(cpm_name, ' ', 11);
  int dot = filename.lastIndexOf('.');
  String base = (dot >= 0) ? filename.substring(0, dot) : filename;
  String ext  = (dot >= 0) ? filename.substring(dot + 1) : "";
  base.toUpperCase();
  ext.toUpperCase();
  for (int i = 0; i < 8 && i < (int)base.length(); i++) cpm_name[i]     = base[i];
  for (int i = 0; i < 3 && i < (int)ext.length();  i++) cpm_name[8 + i] = ext[i];

  // 2. Directory (128 Einträge à 32 Bytes ab Offset 0x5000 = 4096 Bytes) einlesen
  const uint32_t DIR_OFFSET = 0x5000; // Track 2, Seite 0, Sektor 1
  const uint32_t BLK_SIZE   = 2048;   // 2 KB pro Block
  const uint16_t MAX_BLOCKS = 390;    // 0..389 (Block 0 & 1 = Directory)

  uint8_t* dir = (uint8_t*)malloc(4096);
  if (!dir) {
    src.close();
    return false;
  }

  a5105_disk[0].seek(DIR_OFFSET);
  a5105_disk[0].read(dir, 4096);

  // Belegte Blöcke markieren (Block 0 & 1 gehören dem Directory)
  bool used_blk[MAX_BLOCKS] = { false };
  used_blk[0] = true;
  used_blk[1] = true;

  for (int e = 0; e < 128; e++) {
    uint8_t* ent = &dir[e * 32];
    if (ent[0] != 0xE5) { // Aktiver Eintrag
      // Falls Datei schon existiert -> alte Blöcke freigeben & Eintrag als gelöscht markieren
      if (ent[0] == 0x00 && memcmp(&ent[1], cpm_name, 11) == 0) {
        ent[0] = 0xE5;
      } else {
        for (int b = 0; b < 8; b++) {
          uint16_t blk = ent[16 + b * 2] | ((uint16_t)ent[16 + b * 2 + 1] << 8);
          if (blk > 1 && blk < MAX_BLOCKS) used_blk[blk] = true;
        }
      }
    }
  }

  // 3. Datei blockweise (2048 Bytes) in freie Blöcke schreiben & Extents (je 16 KB) anlegen
  uint32_t total_recs   = (fsize + 127) / 128; // Anzahl 128-Byte-Records
  uint32_t total_blocks = (fsize + BLK_SIZE - 1) / BLK_SIZE;
  uint32_t total_ext    = (total_blocks + 7) / 8;

  uint8_t* blk_buf = (uint8_t*)malloc(BLK_SIZE);
  if (!blk_buf) {
    free(dir);
    src.close();
    return false;
  }

  uint32_t recs_left = total_recs;
  uint16_t search_blk = 2;

  for (uint32_t ex = 0; ex < total_ext; ex++) {
    // Freien Directory-Slot suchen
    int free_ent = -1;
    for (int e = 0; e < 128; e++) {
      if (dir[e * 32] == 0xE5) {
        free_ent = e;
        break;
      }
    }
    if (free_ent < 0) {
      free(blk_buf); free(dir); src.close();
      showA5105OSD("FEHLER: Directory im Image voll!");
      return false;
    }

    uint8_t* ent = &dir[free_ent * 32];
    memset(ent, 0x00, 32);
    ent[0] = 0x00; // USER 0
    memcpy(&ent[1], cpm_name, 11);
    ent[12] = ex & 0x1F;
    ent[14] = (ex >> 5) & 0x3F;
    ent[15] = (recs_left >= 128) ? 128 : (uint8_t)recs_left;
    if (recs_left >= 128) recs_left -= 128; else recs_left = 0;

    for (int b = 0; b < 8 && (ex * 8 + b) < total_blocks; b++) {
      while (search_blk < MAX_BLOCKS && used_blk[search_blk]) search_blk++;
      if (search_blk >= MAX_BLOCKS) {
        free(blk_buf); free(dir); src.close();
        showA5105OSD("FEHLER: Kein Speicherplatz im Image!");
        return false;
      }
      used_blk[search_blk] = true;
      ent[16 + b * 2]     = search_blk & 0xFF;
      ent[16 + b * 2 + 1] = (search_blk >> 8) & 0xFF;

      // 2048 Bytes aus SD-Datei lesen (Rest mit 0x1A = CP/M EOF auffüllen) & ins Image schreiben
      memset(blk_buf, 0x1A, BLK_SIZE);
      src.read(blk_buf, BLK_SIZE);
      a5105_disk[0].seek(DIR_OFFSET + (uint32_t)search_blk * BLK_SIZE);
      a5105_disk[0].write(blk_buf, BLK_SIZE);
    }
  }

  // 4. Aktualisiertes Directory zurück ins Image schreiben
  a5105_disk[0].seek(DIR_OFFSET);
  a5105_disk[0].write(dir, 4096);
  a5105_disk[0].flush();

  free(blk_buf);
  free(dir);
  src.close();

  char msg[64];
  snprintf(msg, sizeof(msg), "Importiert nach A: %.8s.%.3s (%u B)", cpm_name, cpm_name + 8, (unsigned)fsize);
  showA5105OSD(msg);
  return true;
}

bool deleteFileFromA5105Image(int idx) {
  if (!a5105_disk_ok[0] || a5105_disk_size[0] < 780000UL || idx < 0 || idx >= img_file_count) {
    return false;
  }

  const char* target_name = img_cpm_names[idx];
  const uint32_t DIR_OFFSET = 0x5000;

  uint8_t* dir = (uint8_t*)malloc(4096);
  if (!dir) return false;

  a5105_disk[0].seek(DIR_OFFSET);
  a5105_disk[0].read(dir, 4096);

  bool deleted = false;
  for (int e = 0; e < 128; e++) {
    uint8_t* ent = &dir[e * 32];
    if (ent[0] > 0x0F) continue;

    char clean[11];
    for (int i = 0; i < 11; i++) clean[i] = ent[1 + i] & 0x7F;

    if (memcmp(clean, target_name, 11) == 0) {
      ent[0] = 0xE5; // Eintrag als gelöscht markieren (gibt Blöcke frei)
      deleted = true;
    }
  }

  if (deleted) {
    a5105_disk[0].seek(DIR_OFFSET);
    a5105_disk[0].write(dir, 4096);
    a5105_disk[0].flush();
  }
  free(dir);

  if (deleted) {
    char msg[64];
    snprintf(msg, sizeof(msg), "Geloescht in LW A: %.8s.%.3s", target_name, target_name + 8);
    showA5105OSD(msg);
  }
  return deleted;
}

void createBlankA5105Image(String name) {
  name.trim();
  if (name.length() == 0 || !sd_ready) return;
  String up = name;
  up.toUpperCase();
  if (!up.endsWith(".IMG") && !up.endsWith(".DSK")) name += ".IMG";
  String path = "/A5105/" + name;

  if (SD.exists(path)) {
    showA5105OSD("FEHLER: Datei existiert bereits!");
    return;
  }

  File f = SD.open(path, FILE_WRITE);
  if (!f) {
    showA5105OSD("FEHLER: Konnte Image nicht anlegen!");
    return;
  }

  showA5105OSD("Erstelle 800 KB Image...", 5000);
  renderA5105Screen();

  // 800 KB (819.200 Bytes = 800 * 1024) mit 0xE5 (CP/M-Leerbyte) füllen
  uint8_t blank[1024];
  memset(blank, 0xE5, sizeof(blank));
  for (int i = 0; i < 800; i++) {
    if (f.write(blank, sizeof(blank)) != sizeof(blank)) {
      f.close();
      SD.remove(path);
      showA5105OSD("FEHLER: SD-Karte voll!");
      return;
    }
  }
  f.close();

  // Neues Image direkt in Laufwerk A: einlegen
  mountA5105Disk(0, name, false);

  char msg[64];
  snprintf(msg, sizeof(msg), "Neues Image angelegt & in A: eingelegt: %s", name.c_str());
  showA5105OSD(msg);
}




void drawA5105OSD() {
  if (osd_until_ms == 0 || millis() > osd_until_ms || osd_text[0] == '\0') {
    osd_until_ms = 0;
    return;
  }
  const uint8_t* font = fabgl::FONT_8x8.data;
  const uint8_t fg = 14, bg = 4; // Gelb auf Dunkelblau
  int len = strlen(osd_text);
  if (len > 80) len = 80;

  for (int gy = 0; gy < 8; gy++) {
    uint8_t* line = DisplayController.getScanline(gy);
    for (int i = 0; i < len; i++) {
      uint8_t bits = font[((uint8_t)osd_text[i] << 3) + gy];
      int dst = i * 4;
      line[dst + 0] = (((bits & 0x80) ? fg : bg) << 4) | ((bits & 0x40) ? fg : bg);
      line[dst + 1] = (((bits & 0x20) ? fg : bg) << 4) | ((bits & 0x10) ? fg : bg);
      line[dst + 2] = (((bits & 0x08) ? fg : bg) << 4) | ((bits & 0x04) ? fg : bg);
      line[dst + 3] = (((bits & 0x02) ? fg : bg) << 4) | ((bits & 0x01) ? fg : bg);
    }
  }
}

// --- SD-KARTEN-MENÜ (F12) & BASIC-AUTO-TYPER ---
//Bildschirm als SCR-Datei speichern
void saveA5105SCR(String name) {
  name.trim();
  if (name.length() == 0 || !sd_ready || !gdc_vram) return;
  String up = name; up.toUpperCase();
  if (!up.endsWith(".SCR")) name += ".SCR";
  String path = "/A5105/" + name;

  bool is_32k = (gdc.pitch >= 80); // SCREEN 3 oder SCREEN 5 = 32 KB, SCREEN 2 = 16 KB
  size_t data_bytes = is_32k ? 0x8000 : 0x4000;

  if (SD.exists(path)) SD.remove(path);
  File f = SD.open(path, FILE_WRITE);
  if (!f) return;

  // Offizieller 7-Byte BIC-A5105 Grafik-Header (0xFD + Start 0xC000 + Ende + Exec 0xC000)
  uint16_t end_addr = is_32k ? 0xFFFF : 0xDFFF;
  uint8_t hdr[7] = {
    0xFD,
    0x00, 0xC0,
    (uint8_t)(end_addr & 0xFF), (uint8_t)(end_addr >> 8),
    0x00, 0xC0
  };
  f.write(hdr, 7);
  f.write((const uint8_t*)&gdc_vram[0x4000], data_bytes);
  f.close();

  char msg[64];
  snprintf(msg, sizeof(msg), "SCR gespeichert: %s (%u KB)", name.c_str(), (unsigned)(data_bytes / 1024));
  showA5105OSD(msg);
}

//Bildschirm als BMP-Datei speichern
void saveA5105BMP(String name) {
  name.trim();
  if (name.length() == 0 || !sd_ready) return;
  String up = name; up.toUpperCase();
  if (!up.endsWith(".BMP")) name += ".BMP";
  String path = "/A5105/" + name;

  // Reines A5105-Bild (ohne SD-Menü und ohne OSD) in den Framebuffer rendern
  uint32_t saved_osd = osd_until_ms;
  osd_until_ms = 0;
  vram_dirty = true;
  renderA5105Screen();
  osd_until_ms = saved_osd;

  if (SD.exists(path)) SD.remove(path);
  File f = SD.open(path, FILE_WRITE);
  if (!f) return;

  // 640x400 24-Bit Windows BMP (exaktes 4:3-Seitenverhältnis wie am Monitor)
  const uint32_t W = 640, H = 400;
  const uint32_t img_size  = W * H * 3;
  const uint32_t file_size = 54 + img_size;

  uint8_t bmp_hdr[54] = {
    'B', 'M',
    (uint8_t)(file_size), (uint8_t)(file_size >> 8), (uint8_t)(file_size >> 16), (uint8_t)(file_size >> 24),
    0, 0, 0, 0,
    54, 0, 0, 0,
    40, 0, 0, 0,
    (uint8_t)(W), (uint8_t)(W >> 8), 0, 0,
    (uint8_t)(H), (uint8_t)(H >> 8), 0, 0,
    1, 0,
    24, 0,
    0, 0, 0, 0,
    (uint8_t)(img_size), (uint8_t)(img_size >> 8), (uint8_t)(img_size >> 16), (uint8_t)(img_size >> 24),
    0x13, 0x0B, 0, 0,
    0x13, 0x0B, 0, 0,
    0, 0, 0, 0,
    0, 0, 0, 0
  };
  f.write(bmp_hdr, 54);

  // BMP wird Bottom-Up gespeichert (Zeile 399 bis 0)
  uint8_t row_buf[640 * 3];
  for (int y = 399; y >= 0; y--) {
    uint8_t* scan = DisplayController.getScanline(y >> 1);
    int dst = 0;
    for (int x = 0; x < 320; x++) {
      uint8_t b  = scan[x];
      uint8_t c0 = (b >> 4) & 0x0F;
      uint8_t c1 = b & 0x0F;
      row_buf[dst++] = pal_bgr[c0][0]; row_buf[dst++] = pal_bgr[c0][1]; row_buf[dst++] = pal_bgr[c0][2];
      row_buf[dst++] = pal_bgr[c1][0]; row_buf[dst++] = pal_bgr[c1][1]; row_buf[dst++] = pal_bgr[c1][2];
    }
    f.write(row_buf, sizeof(row_buf));
  }
  f.close();

  char msg[64];
  snprintf(msg, sizeof(msg), "BMP gespeichert: %s (640x400)", name.c_str());
  showA5105OSD(msg);
}

void startSaveA5105File(String name) {
  name.trim();
  if (name.length() == 0 || !sd_ready || !a5105_ram2) return;
  String up = name;
  up.toUpperCase();
  if (!up.endsWith(".BAS")) name += ".BAS";
  String path = "/A5105/" + name;

  uint16_t prog_end = a5105_ram2[0xF588] | ((uint16_t)a5105_ram2[0xF589] << 8);
  if (prog_end <= 0x8003 || prog_end > 0xE000) {
    showA5105OSD("FEHLER: Kein Programm im Speicher!");
    return;
  }

  uint16_t len = prog_end - 0x8001;
  if (SD.exists(path)) SD.remove(path);
  File f = SD.open(path, FILE_WRITE);
  if (!f) return;

  // Originales A5105-Diskettenformat: 1-Byte-Kennung 0xFF + Programmspeicher 0x8001..prog_end
  f.write((uint8_t)0xFF);
  f.write(&a5105_ram2[0x8001], len);
  f.close();
  char msg[64];
  snprintf(msg, sizeof(msg), "Gespeichert: /A5105/%s (%u Bytes)", name.c_str(), len + 1);
  showA5105OSD(msg);
}

void importAllFilesToA5105Image() {
  if (!sd_ready || !a5105_disk_ok[0]) {
    showA5105OSD("FEHLER: Kein Image in LW A: eingelegt!");
    return;
  }
  if (a5105_disk_size[0] < 780000UL) {
    showA5105OSD("FEHLER: Nur 800-KB-Images unterstuetzt!");
    return;
  }

  int ok_count   = 0;
  int skip_count = 0;

  for (int i = 0; i < sd_file_count; i++) {
    String up = sd_files[i];
    up.toUpperCase();
    // Disk-Images (.IMG / .DSK) überspringen
    if (up.endsWith(".IMG") || up.endsWith(".DSK")) {
      skip_count++;
      continue;
    }

    char progress[64];
    snprintf(progress, sizeof(progress), "Importiere (%d/%d): %s...", i + 1, sd_file_count, sd_files[i].c_str());
    showA5105OSD(progress, 3000);
    renderA5105Screen();

    if (importFileToA5105Image(sd_files[i])) {
      ok_count++;
    } else {
      break; // Abbrechen, falls Image-Directory oder Speicherplatz voll ist
    }
  }

  char msg[64];
  snprintf(msg, sizeof(msg), "Batch-Import fertig: %d Dateien nach LW A: kopiert!", ok_count);
  showA5105OSD(msg, 3500);
}


void scanA5105SDFiles() {
  sd_file_count  = 0;
  sd_menu_sel    = 0;
  sd_menu_scroll = 0;
  if (!sd_ready) return;

  File root = SD.open("/A5105");
  if (!root) return;
  while (sd_file_count < 128) {
    File entry = root.openNextFile();
    if (!entry) break;
    if (!entry.isDirectory()) {
      String name = String(entry.name());
      int slash = name.lastIndexOf('/');
      if (slash >= 0) name = name.substring(slash + 1);

      if (name.length() > 0 && !name.startsWith(".")) {
        sd_files[sd_file_count++] = name;
      }
    }
    entry.close();
  }
  root.close();
}


void renderA5105SDMenu() {
  const uint8_t* font = fabgl::FONT_8x8.data;
  const uint8_t fg = 15, bg = 1, hi_fg = 0, hi_bg = 14;

  auto drawRow = [&](int row, const char* txt, uint8_t c_fg, uint8_t c_bg) {
    uint8_t fill = (c_bg << 4) | c_bg;
    for (int gy = 0; gy < 8; gy++) {
      int y = 4 + (row << 3) + gy;
      if (y < 200) memset(DisplayController.getScanline(y), fill, 320);
    }
    for (int i = 0; txt[i] != '\0' && i < 80; i++) {
      uint8_t ch = (uint8_t)txt[i];
      for (int gy = 0; gy < 8; gy++) {
        int y = 4 + (row << 3) + gy;
        if (y >= 200) continue;
        uint8_t bits = font[(ch << 3) + gy];
        uint8_t* line = DisplayController.getScanline(y);
        int dst = i * 4;
        line[dst + 0] = (((bits & 0x80) ? c_fg : c_bg) << 4) | ((bits & 0x40) ? c_fg : c_bg);
        line[dst + 1] = (((bits & 0x20) ? c_fg : c_bg) << 4) | ((bits & 0x10) ? c_fg : c_bg);
        line[dst + 2] = (((bits & 0x08) ? c_fg : c_bg) << 4) | ((bits & 0x04) ? c_fg : c_bg);
        line[dst + 3] = (((bits & 0x02) ? c_fg : c_bg) << 4) | ((bits & 0x01) ? c_fg : c_bg);
      }
    }
  };

  drawRow(0, " ROBOTRON BIC A5105 - SD-KARTEN-DATEIMANAGER (/A5105)", hi_fg, hi_bg);
  drawRow(1, " ------------------------------------------------------------------------------", fg, bg);

  if (img_view_active) {
    char hdr[84];
    snprintf(hdr, sizeof(hdr), " IMAGE-INHALT LW A: (%s) - EXPORT AUF SD", a5105_disk_name[0].c_str());
    drawRow(0, hdr, hi_fg, hi_bg);
    drawRow(1, " ------------------------------------------------------------------------------", fg, bg);

    if (!a5105_disk_ok[0] || a5105_disk_size[0] < 780000UL) {
      drawRow(4, "  Kein gueltiges 800-KB-Image in Laufwerk A: eingelegt!", 12, bg);
    } else if (img_file_count == 0) {
      drawRow(4, "  Das Image in Laufwerk A: ist leer.", 14, bg);
    } else {
      if (img_menu_sel < img_menu_scroll) img_menu_scroll = img_menu_sel;
      if (img_menu_sel >= img_menu_scroll + 18) img_menu_scroll = img_menu_sel - 17;

      for (int r = 0; r < 18; r++) {
        int idx = img_menu_scroll + r;
        if (idx < img_file_count) {
          char buf[84];
          snprintf(buf, sizeof(buf), "  %s %-68s", (idx == img_menu_sel) ? ">" : " ", img_disp_names[idx].c_str());
          drawRow(2 + r, buf, (idx == img_menu_sel) ? hi_fg : fg, (idx == img_menu_sel) ? hi_bg : bg);
        } else {
          drawRow(2 + r, "", fg, bg);
        }
      }
    }
    if (img_del_confirm && img_file_count > 0) {
      char cbuf[84];
      snprintf(cbuf, sizeof(cbuf), "  WIRKLICH LOESCHEN: %.8s.%.3s ?  [J] Ja   [N / ESC] Nein",
               img_cpm_names[img_menu_sel], img_cpm_names[img_menu_sel] + 8);
      drawRow(20, cbuf, hi_fg, hi_bg); // Schwarz auf Gelb als Warnung
      drawRow(21, " ------------------------------------------------------------------------------", fg, bg);
      drawRow(22, " [J] Unwiderruflich loeschen              [N / ESC] Abbrechen", 14, bg);
      drawRow(23, "", fg, bg);
    } else {
      drawRow(20, "", fg, bg);
      drawRow(21, " ------------------------------------------------------------------------------", fg, bg);
      drawRow(22, " [ENTER] Export auf SD   [ENTF] Im Image loeschen   [ESC / X] Zurueck", 14, bg);
      drawRow(23, "", fg, bg);
    }
    return;
  }

  if (!sd_ready) {
    drawRow(4, "  Keine SD-Karte erkannt! (CS=13, MOSI=12, MISO=35, SCK=14)", 12, bg);
  } else if (sd_file_count == 0) {
    drawRow(4, "  Keine Dateien in /A5105 gefunden.", 14, bg);
  } else {
    if (sd_menu_sel < sd_menu_scroll) sd_menu_scroll = sd_menu_sel;
    if (sd_menu_sel >= sd_menu_scroll + 18) sd_menu_scroll = sd_menu_sel - 17;

    for (int r = 0; r < 18; r++) {
      int idx = sd_menu_scroll + r;
      if (idx < sd_file_count) {
        char buf[84];
        snprintf(buf, sizeof(buf), "  %s %-68s", (idx == sd_menu_sel) ? ">" : " ", sd_files[idx].c_str());
        drawRow(2 + r, buf, (idx == sd_menu_sel) ? hi_fg : fg, (idx == sd_menu_sel) ? hi_bg : bg);
      } else {
        drawRow(2 + r, "", fg, bg);
      }
    }
  }

  if (sd_save_prompt) {
    const char* ext_lbl = (sd_save_mode == 1) ? ".SCR" :
                          ((sd_save_mode == 2) ? ".BMP" :
                           ((sd_save_mode == 3) ? ".IMG" : ".BAS"));
    char pbuf[84];
    snprintf(pbuf, sizeof(pbuf), "  DATEINAME FUER %s (/A5105/): %s_", ext_lbl, sd_save_name.c_str());
    drawRow(20, pbuf, hi_fg, hi_bg);
    drawRow(21, " ------------------------------------------------------------------------------", fg, bg);
    drawRow(22, " [A-Z / 0-9] Name eingeben   [ENTER] Ausfuehren   [ESC] Abbrechen", 14, bg);
    drawRow(23, "", fg, bg);
  } else {
    char drv_buf[84];
    snprintf(drv_buf, sizeof(drv_buf), "  LW A: %-28s | LW B: %-28s",
             a5105_disk_name[0].c_str(), a5105_disk_name[1].c_str());
    drawRow(20, drv_buf, 11, bg); // Hellgelb für aktive Laufwerke
    drawRow(21, " ------------------------------------------------------------------------------", fg, bg);
    drawRow(22, " [ENTER] -> A:   [2] -> B:   [1/E] Eject A:   [0] Eject B:   [N] Neu .IMG", 14, bg);
    drawRow(23, " [I] Imp [A] Alle [X] Exp/Del [S] .BAS [G] .SCR [B] .BMP [ESC] Zurueck", fg, bg);
  }
}


void startLoadA5105File(const String& filename) {
  String path = "/A5105/" + filename;
  String up = filename;
  up.toUpperCase();

  if (up.endsWith(".IMG") || up.endsWith(".DSK")) {
    mountA5105Disk(0, filename, true);
    return;
  }

  // -1. Windows-BMP (.BMP) importieren, auf 320x200 skalieren & nach SCREEN 5 (gdc_vram[0x4000..]) konvertieren
  if (up.endsWith(".BMP")) {
    File f = SD.open(path, FILE_READ);
    if (f && gdc_vram) {
      uint8_t hdr[54];
      if (f.read(hdr, 54) == 54 && hdr[0] == 'B' && hdr[1] == 'M') {
        uint32_t data_off = hdr[10] | (hdr[11] << 8) | (hdr[12] << 16) | (hdr[13] << 24);
        int32_t  bmp_w    = (int32_t)(hdr[18] | (hdr[19] << 8) | (hdr[20] << 16) | (hdr[21] << 24));
        int32_t  bmp_h    = (int32_t)(hdr[22] | (hdr[23] << 8) | (hdr[24] << 16) | (hdr[25] << 24));
        uint16_t bpp      = hdr[28] | (hdr[29] << 8);
        uint32_t comp     = hdr[30] | (hdr[31] << 8) | (hdr[32] << 16) | (hdr[33] << 24);

        bool top_down = (bmp_h < 0);
        if (bmp_h < 0) bmp_h = -bmp_h;

        if (comp == 0 && (bpp == 24 || bpp == 8) && bmp_w > 0 && bmp_h > 0) {
          // Optionales 8-Bit-Paletten-Lookup einlesen
          uint8_t bmp_pal[256][3];
          if (bpp == 8) {
            f.seek(54);
            for (int i = 0; i < 256; i++) {
              uint8_t entry[4] = {0};
              f.read(entry, 4);
              bmp_pal[i][0] = entry[0]; // B
              bmp_pal[i][1] = entry[1]; // G
              bmp_pal[i][2] = entry[2]; // R
            }
          }

          memset(&gdc_vram[0x4000], 0x00, 0x8000);
          uint32_t row_stride = ((uint32_t)bmp_w * (bpp / 8) + 3) & ~3UL;
          uint8_t* row_buf = (uint8_t*)malloc(row_stride);

          if (row_buf) {
            for (int dy = 0; dy < 200; dy++) {
              int sy = (int)((uint32_t)dy * (uint32_t)bmp_h / 200);
              int file_row = top_down ? sy : (bmp_h - 1 - sy);
              f.seek(data_off + (uint32_t)file_row * row_stride);
              f.read(row_buf, row_stride);

              uint32_t vram_row = 0x4000 + (uint32_t)dy * 80;
              for (int w = 0; w < 80; w++) {
                uint16_t cell = 0;
                for (int p = 0; p < 4; p++) {
                  int dx = w * 4 + p;
                  int sx = (int)((uint32_t)dx * (uint32_t)bmp_w / 320);
                  uint8_t b, g, r;
                  if (bpp == 24) {
                    b = row_buf[sx * 3 + 0];
                    g = row_buf[sx * 3 + 1];
                    r = row_buf[sx * 3 + 2];
                  } else {
                    uint8_t idx = row_buf[sx];
                    b = bmp_pal[idx][0];
                    g = bmp_pal[idx][1];
                    r = bmp_pal[idx][2];
                  }

                  // Nächste der 16 A5105-Farben (pal_bgr) bestimmen
                  uint8_t best_c = 0;
                  uint32_t best_dist = 0xFFFFFFFF;
                  for (uint8_t c = 0; c < 16; c++) {
                    int db = (int)b - (int)pal_bgr[c][0];
                    int dg = (int)g - (int)pal_bgr[c][1];
                    int dr = (int)r - (int)pal_bgr[c][2];
                    uint32_t dist = (uint32_t)(dr * dr + dg * dg + db * db);
                    if (dist < best_dist) {
                      best_dist = dist;
                      best_c = c;
                      if (dist == 0) break;
                    }
                  }

                  // Pixel p in SCREEN-5-Wort eintragen (Bits p, p+4, p+8, p+12)
                  if (best_c & 0x01) cell |= (1U << p);
                  if (best_c & 0x02) cell |= (1U << (p + 4));
                  if (best_c & 0x04) cell |= (1U << (p + 8));
                  if (best_c & 0x08) cell |= (1U << (p + 12));
                }
                gdc_vram[(vram_row + w) & 0xFFFF] = cell;
              }
            }
            free(row_buf);
          }

          gdc.pram[0] = 0x00;
          gdc.pram[1] = 0x40;
          gdc.pitch   = 80;
          vis_mode    = 0x10; // SCREEN 5 (320x200, 16 Farben)
          vram_dirty  = true;

          char msg[64];
          snprintf(msg, sizeof(msg), "BMP importiert: %s (%dx%d -> SCREEN 5)", filename.c_str(), (int)bmp_w, (int)bmp_h);
          showA5105OSD(msg);
        } else {
          showA5105OSD("FEHLER: Nur unkomprimierte 8/24-Bit BMPs!");
        }
      }
      f.close();
    }
    return;
  }

  // 0. Screenshot / VRAM-Dump (.SCR / .PIC) direkt nach gdc_vram[0x4000..] laden & anzeigen
  if (up.endsWith(".SCR") || up.endsWith(".PIC")) {
    File f = SD.open(path, FILE_READ);

    if (f && gdc_vram) {
      size_t hdr = 0;
      size_t sz = f.size();
      // 7-Byte A5105-Grafik-/BSAVE-Header (Kennbyte 0xFD oder 0xFE + Start + Ende + Exec) überspringen!
      if (sz > 7 && (f.peek() == 0xFD || f.peek() == 0xFE)) {
        f.seek(7);
        sz -= 7;
      }

      memset(&gdc_vram[0x4000], 0x00, 0x8000);
      size_t max_bytes = (sz > 0x8000) ? 0x8000 : sz;
      f.read((uint8_t*)&gdc_vram[0x4000], max_bytes);
      f.close();

      gdc.pram[0] = 0x00;
      gdc.pram[1] = 0x40;
      if (max_bytes >= 24000) {
        gdc.pitch = 80;
        vis_mode  = 0x10; // SCREEN 5 (320x200, 16 Farben)
      } else {
        gdc.pitch = 40;
        vis_mode  = 0x12; // SCREEN 2 (320x200, 4 Farben)
      }
      vram_dirty = true;

      char msg[64];
      snprintf(msg, sizeof(msg), "Bild geladen: %s (%s)",
               filename.c_str(), (max_bytes >= 24000) ? "SCREEN 5" : "SCREEN 2");
      showA5105OSD(msg);
    }
    return;
  }

  // 1. Maschinencode (.BIN) direkt nach a5105_ram2 laden
  if (up.endsWith(".BIN")) {
    File f = SD.open(path, FILE_READ);
    if (f && a5105_ram2) {
      size_t sz = f.size();
      uint16_t load_addr = 0x8000;
      if (sz > 4) {
        uint8_t hdr[4];
        f.read(hdr, 4);
        uint16_t a1 = hdr[0] | (hdr[1] << 8);
        uint16_t a2 = hdr[2] | (hdr[3] << 8);
        if (a1 >= 0x8000 && a2 >= a1 && (size_t)(a2 - a1 + 5) == sz) {
          load_addr = a1;
        } else {
          f.seek(0);
        }
      }
      uint32_t ptr = load_addr;
      while (f.available() && ptr <= 0xFFFF) {
        a5105_ram2[ptr++] = f.read();

      }
      f.close();
      //Serial.printf("BIN geladen: %s -> 0x%04X (%u Bytes)\n", filename.c_str(), load_addr, (unsigned)(ptr - load_addr));
    }
    return;
  }

  // 2. Originales A5105-Diskettenformat (Startbyte 0xFF = tokenisiertes RBASIC)
  File f = SD.open(path, FILE_READ);
  if (!f || !a5105_ram2) return;

  if (f.size() > 4 && f.peek() == 0xFF) {
    f.read(); // 0xFF überspringen
    memset(&a5105_ram2[0x8000], 0x00, 0x6000);
    size_t rd = f.read(&a5105_ram2[0x8001], 0x5FFE);
    f.close();

    // Echtes Programmende über verkettete Zeilenliste ab 0x8001 bestimmen
    uint16_t cur = 0x8001;
    uint32_t max_end = 0x8001 + rd;
    while (cur < max_end && cur < 0xDFFE) {
      uint16_t nxt = a5105_ram2[cur] | ((uint16_t)a5105_ram2[cur + 1] << 8);
      if (nxt == 0x0000 || nxt <= cur || nxt >= 0xE000) {
        cur += 2;
        break;
      }
      cur = nxt;
    }
    a5105_ram2[0xF588] = cur & 0xFF; a5105_ram2[0xF589] = (cur >> 8) & 0xFF;
    a5105_ram2[0xF58A] = cur & 0xFF; a5105_ram2[0xF58B] = (cur >> 8) & 0xFF;
    a5105_ram2[0xF58C] = cur & 0xFF; a5105_ram2[0xF58D] = (cur >> 8) & 0xFF;

    const char* cmd = "LIST\r";
    for (int i = 0; cmd[i] != '\0'; i++) {
      uint8_t tail = a5105_ram2[0xF580];
      a5105_ram2[0xF581 + tail] = (uint8_t)cmd[i];
      a5105_ram2[0xF580] = (tail + 1) % 39;
    }
    showA5105OSD("RBASIC-Programm geladen!");
    return;
  }
  f.close();

  // 3. Reiner ASCII-Quelltext (.BAS / .TXT) über Auto-Typer einlesen
  if (autotype_file) autotype_file.close();
  autotype_file = SD.open(path, FILE_READ);
  if (autotype_file) {
    autotype_active = true;
    autotype_phase  = 0;
    //Serial.printf("Lade ASCII-BASIC: %s\n", filename.c_str());
  }
}

void processA5105AutoTyper() {
  if (!autotype_active) return;

  // Zeichen direkt in den A5105-Tastaturpuffer (0xF581..0xF5A7, Head=0xF57F, Tail=0xF580) schreiben!
  if (!a5105_ram2) {
    autotype_active = false;
    return;
  }
  uint8_t head = a5105_ram2[0xF57F];
  uint8_t tail = a5105_ram2[0xF580];
  if (head != tail) return; // Warten, bis RBASIC das vorherige Zeichen verarbeitet hat

  auto pushChar = [&](uint8_t ch) {
    // RBASIC-Ringpuffer ab 0xF581 (39 Zeichen, Indices 0..38)
    uint8_t next_tail = (tail + 1) % 39;
    a5105_ram2[0xF581 + tail] = ch;
    a5105_ram2[0xF580] = next_tail;
  };

  static const char* prefix = "NEW\r";
  static int pre_idx = 0;

  if (autotype_phase == 0) {
    if (prefix[pre_idx] != '\0') {
      pushChar((uint8_t)prefix[pre_idx++]);
    } else {
      pre_idx = 0;
      autotype_phase = 1;
    }
    return;
  }

  if (autotype_phase == 1) {
    while (autotype_file.available()) {
      int c = autotype_file.read();
      if (c < 0) break;
      if (c == '\n') continue; // LF ignorieren, CR reicht für ENTER
      if (c == '\r') {
        pushChar(0x0D);
        return;
      }
      if (c >= 32 && c <= 255) {
        pushChar((uint8_t)c);
        return;
      }
    }
    autotype_file.close();
    autotype_phase = 2;
    pre_idx = 0;
    return;
  }

  if (autotype_phase == 2) {
    static const char* suffix = "\rRUN\r";
    if (suffix[pre_idx] != '\0') {
      pushChar((uint8_t)suffix[pre_idx++]);
    } else {
      pre_idx = 0;
      autotype_active = false;
      //Serial.println("RBASIC-Programm fertig geladen und gestartet.");
    }
  }
}



void renderA5105HexMonitor() {
  const uint8_t* font = fabgl::FONT_8x8.data;
  const uint8_t fg = 15; // Weiß
  const uint8_t bg = 4;  // Dunkelblau
  const uint8_t hi = 11; // Gelb

  auto drawStr = [&](int col, int row, const char* txt, uint8_t c_fg) {
    int i = 0;
    for (; txt[i] != '\0' && (col + i) < 80; i++) {
      uint8_t ch = (uint8_t)txt[i];
      for (int gy = 0; gy < 8; gy++) {
        uint8_t bits = font[(ch << 3) + gy];
        uint8_t* line = DisplayController.getScanline(4 + (row << 3) + gy);
        int dst = (col + i) * 4;
        line[dst + 0] = (((bits & 0x80) ? c_fg : bg) << 4) | ((bits & 0x40) ? c_fg : bg);
        line[dst + 1] = (((bits & 0x20) ? c_fg : bg) << 4) | ((bits & 0x10) ? c_fg : bg);
        line[dst + 2] = (((bits & 0x08) ? c_fg : bg) << 4) | ((bits & 0x04) ? c_fg : bg);
        line[dst + 3] = (((bits & 0x02) ? c_fg : bg) << 4) | ((bits & 0x01) ? c_fg : bg);
      }
    }
    for (; (col + i) < 80; i++) {
      for (int gy = 0; gy < 8; gy++) {
        memset(DisplayController.getScanline(4 + (row << 3) + gy) + (col + i) * 4, 0x44, 4);
      }
    }
  };

  char line_buf[84];
  snprintf(line_buf, sizeof(line_buf),
           "A5105 HEX-MON [%s] | PC:%04X | SLOT:%02X | IFF1:%d | ADDR:%04X",
           (hex_mon_view == 0) ? "Z80-RAM/ROM" : "GDC-VRAM(W)",
           cpu.getPC(), slot_reg, cpu.getIFF1() ? 1 : 0, hex_mon_addr);
  drawStr(0, 0, line_buf, hi);
  drawStr(0, 1, "--------------------------------------------------------------------------------", fg);

  for (int r = 0; r < 18; r++) {
    uint16_t row_addr = (hex_mon_addr + r * 16) & 0xFFFF;
    char hex_part[52];
    char asc_part[18];
    int hp = 0;
    if (hex_mon_view == 0) {
      // Z80-Adressraum (16 Bytes pro Zeile)
      for (int b = 0; b < 16; b++) {
        uint8_t val = readByte(nullptr, (row_addr + b) & 0xFFFF);
        hp += snprintf(hex_part + hp, sizeof(hex_part) - hp, "%02X%s", val, (b == 7) ? "  " : " ");
        asc_part[b] = (val >= 32 && val < 127) ? (char)val : '.';
      }
      asc_part[16] = '\0';
      snprintf(line_buf, sizeof(line_buf), "%04X: %s | %s", row_addr, hex_part, asc_part);
    } else {
      // uPD7220 GDC-VRAM (8 Worte à 16 Bit pro Zeile)
      uint16_t w_addr = (hex_mon_addr + r * 8) & 0xFFFF;
      for (int b = 0; b < 8; b++) {
        uint16_t w = gdc_vram ? gdc_vram[(w_addr + b) & 0xFFFF] : 0;
        hp += snprintf(hex_part + hp, sizeof(hex_part) - hp, "%04X  ", w);
        uint8_t lo = w & 0xFF, hi_b = (w >> 8) & 0xFF;
        asc_part[b * 2 + 0] = (lo >= 32 && lo < 127) ? (char)lo : '.';
        asc_part[b * 2 + 1] = (hi_b >= 32 && hi_b < 127) ? (char)hi_b : '.';
      }
      asc_part[16] = '\0';
      snprintf(line_buf, sizeof(line_buf), "%04X: %s | %s", w_addr, hex_part, asc_part);
    }
    drawStr(0, 2 + r, line_buf, fg);
  }

  drawStr(0, 20, "", fg);
  drawStr(0, 21, "--------------------------------------------------------------------------------", fg);
  drawStr(0, 22, "HOCH/RUNTER: +/-16 | BILD: +/-256 | SPACE: 1-STEP | V: Z80<->VRAM | F9: ENDE", hi);
  drawStr(0, 23, "SCHNELLWAHL: [0] 0000  [1] 1790  [4] 4740  [8] 8000  [F] FD00 (IRQ-TABELLE)", hi);
}

// Hilfsfunktion: Schreibt ein 16-Bit-Wort gemäß GDC-Modus (mod) und Maske ins VRAM
inline void gdcWriteWord(uint32_t addr, uint16_t data) {
  if (!gdc_vram) return;
  vram_dirty = true;
  uint16_t a = addr & 0xFFFF;
  uint16_t m = gdc.mask;
  uint16_t cur = gdc_vram[a];

  switch (gdc.mod & 0x03) {
    case 0: gdc_vram[a] = (cur & ~m) | (data & m); break; // Replace
    case 1: gdc_vram[a] = cur ^ (data & m);        break; // Complement (XOR)
    case 2: gdc_vram[a] = cur & ~(data ? (data & m) : m); break; // Reset
    case 3: gdc_vram[a] = cur | (data ? (data & m) : m);  break; // Set
  }
}

// Zeichnet einen einzelnen Pixel an aktueller (ead, dad) und bewegt (ead, dad) in Richtung dir (0..7)
void gdcStepDir(uint8_t dir) {
  // 8 Richtungen des uPD7220 (0=Down, 1=DownRight, 2=Right, 3=UpRight, 4=Up, 5=UpLeft, 6=Left, 7=DownLeft)
  static const int8_t dx[8] = {  0,  1,  1,  1,  0, -1, -1, -1 };
  static const int8_t dy[8] = {  1,  1,  0, -1, -1, -1,  0,  1 };

  int sx = dx[dir & 7];
  int sy = dy[dir & 7];

  if (sx > 0) {
    if (gdc.dad == 0x8000) {
      gdc.dad = 0x0001;
      gdc.ead++;
    }
    else gdc.dad <<= 1;
  } else if (sx < 0) {
    if (gdc.dad == 0x0001) {
      gdc.dad = 0x8000;
      gdc.ead--;
    }
    else gdc.dad >>= 1;
  }
  if (sy > 0) gdc.ead += gdc.pitch;
  else if (sy < 0) gdc.ead -= gdc.pitch;
}

void gdcWritePixelRMW(uint32_t ead, uint16_t bit_mask, uint16_t color_mask) {
  if (!gdc_vram) return;
  vram_dirty = true;
  uint16_t addr = ead & 0xFFFF;
  uint16_t cur  = gdc_vram[addr];
  uint16_t val  = color_mask & bit_mask;
  switch (gdc.mod & 0x03) {
    case 0: gdc_vram[addr] = (cur & ~bit_mask) | val; break; // Replace
    case 1: gdc_vram[addr] = cur ^ val; break;               // XOR
    case 2: gdc_vram[addr] = cur | val; break;               // OR
    case 3: gdc_vram[addr] = cur & (~bit_mask | val); break; // AND
  }
}

void gdcStepPixel(uint8_t dir) {
  // uPD7220 8-Richtungs-Schritt im Grafikmodus (ead + rotierendes Bit dad)
  int dx = 0, dy = 0;
  switch (dir & 0x07) {
    case 0: dy =  1; break;          // unten
    case 1: dx =  1; dy =  1; break; // unten rechts
    case 2: dx =  1; break;          // rechts
    case 3: dx =  1; dy = -1; break; // oben rechts
    case 4: dy = -1; break;          // oben
    case 5: dx = -1; dy = -1; break; // oben links
    case 6: dx = -1; break;          // links
    case 7: dx = -1; dy =  1; break; // unten links
  }
  if (dy != 0) gdc.ead += dy * gdc.pitch;
  if (dx > 0) {
    gdc.dad = (gdc.dad << 1) | (gdc.dad >> 15);
    if (gdc.dad & 0x0001) gdc.ead++;
  } else if (dx < 0) {
    gdc.dad = (gdc.dad >> 1) | (gdc.dad << 15);
    if (gdc.dad & 0x8000) gdc.ead--;
  }
}

void gdcExecuteVector() {
  uint8_t type = (gdc.fig_type >> 3) & 0x1F;
  uint16_t count = gdc.dc + 1;

  if (type == 0) {
    if (gdc.ead == 0x4050 && gdc.dad == 0x0001) return;
    gdcWritePixelRMW(gdc.ead, gdc.dad, gdc.mask);
    gdcStepPixel(gdc.dir);
  } else if (type == 1) {
    // Gerade (LINE - Bresenham im uPD7220)
    int16_t err = gdc.d;
    uint8_t dir_diag = (gdc.dir + 1) & 0x07;
    for (uint16_t i = 0; i < count; i++) {
      gdcWritePixelRMW(gdc.ead, gdc.dad, gdc.mask);
      if (err >= 0) {
        gdcStepPixel(dir_diag);
        err += gdc.d2;
      } else {
        gdcStepPixel(gdc.dir);
        err += gdc.d1;
      }
    }
  } else if (type == 2) {
    // Graphics Character (GCHRD 0x68 / VECTW fig_type=0x10..0x17): 8x8 Zeichen aus gdc.pram[8..15] zeichnen!
    uint32_t start_ead = gdc.ead;
    uint16_t start_dad = gdc.dad;
    for (int row = 0; row < 8; row++) {
      uint8_t bits = gdc.pram[8 + (7 - row)]; // PRAM[15] = oberste Zeile, PRAM[8] = unterste Zeile
      gdc.ead = start_ead;
      gdc.dad = start_dad;
      for (int col = 0; col < 8; col++) {
        if (bits & (0x80 >> col)) {
          gdcWritePixelRMW(gdc.ead, gdc.dad, gdc.mask);
        }
        gdcStepPixel(2); // 1 Pixel nach rechts
      }
      // 1 Zeile nach oben oder unten je nach dir (bei dir=2 standardmäßig 1 Zeile runter)
      start_ead += gdc.pitch;
    }
  } else if (type == 4) {
    // Kreisbogen / Ellipse (CIRCLE - Bresenham im uPD7220)
    int16_t err = gdc.d;
    uint8_t dir_tan  = gdc.dir & 0x07;
    uint8_t dir_diag = (gdc.dir + 1) & 0x07;
    for (uint16_t i = 0; i < count; i++) {
      gdcWritePixelRMW(gdc.ead, gdc.dad, gdc.mask);
      if (err >= 0) {
        gdcStepPixel(dir_diag);
        err += gdc.d2;
      } else {
        gdcStepPixel(dir_tan);
        err += gdc.d1;
      }
    }
  } else {
    // Rechteck / Area Fill (CLS im Grafikmodus)
    for (uint16_t i = 0; i < count; i++) {
      gdcWriteWord(gdc.ead, gdc.mask);
      gdc.ead++;
    }
  }
  gdc.dc = 0;
}

void gdcHandleCommand(uint8_t cmd) {
  gdc.cmd = cmd;
  gdc.param_idx = 0;
  gdc.param_need = 0;

  static int boot_cmds = 0;
  boot_cmds++;

  if ((cmd & 0xE0) == 0xA0) {                       // RDAT (Read Data from VRAM into FIFO)
    gdc.cmd = cmd;
    gdc.param_need = 0;
    gdc.fifo_r = 0;
    gdc.fifo_w = 0;
    uint8_t type = (cmd >> 3) & 0x03;
    uint16_t count = (gdc.dc > 0) ? (gdc.dc + 1) : 128; // Bis zu 128 Worte (INBCDE-Maximum!) bereitstellen
    for (uint16_t i = 0; i < count && gdc.fifo_w < 254; i++) {
      uint16_t w = gdc_vram ? gdc_vram[(gdc.ead + i) & 0xFFFF] : 0;
      if (type == 0) {
        gdc.fifo_out[gdc.fifo_w++] = w & 0xFF;
        gdc.fifo_out[gdc.fifo_w++] = (w >> 8) & 0xFF;
      } else if (type == 2) {
        gdc.fifo_out[gdc.fifo_w++] = w & 0xFF;
      } else if (type == 3) {
        gdc.fifo_out[gdc.fifo_w++] = (w >> 8) & 0xFF;
      }
    }
    gdc.dc = 0;
    return;
  }
  else if (cmd == 0x00 || cmd == 0x01 || cmd == 0x09) { // RESET
    gdc.display_on = (cmd == 0x09);
  } else if (cmd == 0x0D || cmd == 0x6B) {          // START / BCTRL=1
    gdc.display_on = true;
  } else if (cmd == 0x0C || cmd == 0x05) {          // STOP / BCTRL=0
    gdc.display_on = false;
  } else if ((cmd & 0xFE) == 0x0E) {                // SYNC
    gdc.param_need = 8;
  } else if (cmd == 0x47) {                         // PITCH
    gdc.param_need = 1;
  } else if (cmd == 0x4B) {                         // CSRFORM
    gdc.param_need = 3;
  } else if (cmd == 0x49) {                         // CSRW (Cursor Address Write)
    gdc.param_need = 3;
  } else if (cmd == 0xE0) {                         // CSRR (Cursor Address Read -> 5 Bytes in FIFO)
    gdc.fifo_r = 0; gdc.fifo_w = 5;
    gdc.fifo_out[0] = gdc.ead & 0xFF;
    gdc.fifo_out[1] = (gdc.ead >> 8) & 0xFF;
    gdc.fifo_out[2] = (gdc.ead >> 16) & 0x03;
    gdc.fifo_out[3] = gdc.dad & 0xFF;
    gdc.fifo_out[4] = (gdc.dad >> 8) & 0xFF;
  } else if ((cmd & 0xF0) == 0x70) {                // PRAM Write (Startadresse 0x70..0x7F)
    gdc.param_need = 16 - (cmd & 0x0F);
  } else if (cmd == 0x4C) {                         // VECTW (bis zu 11 Parameter, ab Byte 3 gültig)
    gdc.param_need = 11;
  } else if (cmd == 0x6C || cmd == 0x68) {          // VECTE (0x6C) oder GCHRD (0x68 = Graphics Character)
    gdcExecuteVector();
  } else if (cmd == 0x4A) {                         // MASK
    gdc.param_need = 2;
  } else if ((cmd & 0xE4) == 0x20) {                // WDAT (Write Data -> 1 oder 2 Parameterbytes!)
    gdc.mod = cmd & 0x03;
    uint8_t type = (cmd >> 3) & 0x03;
    gdc.param_need = (type == 0) ? 2 : 1;
  } else if ((cmd & 0xE4) == 0xA0) {                // RDAT (Read Data -> Wort in FIFO)
    uint16_t w = gdc_vram ? gdc_vram[gdc.ead & 0xFFFF] : 0;
    gdc.fifo_r = 0; gdc.fifo_w = 2;
    gdc.fifo_out[0] = w & 0xFF;
    gdc.fifo_out[1] = (w >> 8) & 0xFF;
    gdc.ead++;
  } else if (cmd == 0x46) {                         // ZOOM
    gdc.param_need = 1;
  } else if ((cmd & 0xE0) == 0xA0) {                // RDAT (Read Data from VRAM into GDC-FIFO!)
    uint8_t type = (cmd >> 3) & 0x03;
    uint16_t count = (gdc.dc > 0) ? (gdc.dc + 1) : 1;
    gdc.fifo_r = 0;
    gdc.fifo_w = 0;
    for (uint16_t i = 0; i < count && gdc.fifo_w < 250; i++) {
      uint16_t w = gdc_vram ? gdc_vram[gdc.ead & 0xFFFF] : 0;
      if (type == 0) {
        gdc.fifo_out[gdc.fifo_w++] = w & 0xFF;
        gdc.fifo_out[gdc.fifo_w++] = (w >> 8) & 0xFF;
      } else if (type == 2) {
        gdc.fifo_out[gdc.fifo_w++] = w & 0xFF;
      } else if (type == 3) {
        gdc.fifo_out[gdc.fifo_w++] = (w >> 8) & 0xFF;
      }
      gdc.ead++;
    }
    gdc.dc = 0;
  }
}


void gdcHandleParam(uint8_t val) {
  if (gdc.param_need <= 0) return;
  gdc.params[gdc.param_idx++] = val;
  gdc.param_need--;

  uint8_t cmd = gdc.cmd;

  // VECTW (0x4C): Schrittweise auswerten (oft nur 3 Bytes vor WDAT)
  if (cmd == 0x4C) {
    if (gdc.param_idx == 1) {
      gdc.fig_type = gdc.params[0];
      gdc.dir      = gdc.params[0] & 0x07;
    } else if (gdc.param_idx == 3) {
      gdc.dc       = gdc.params[1] | ((uint16_t)(gdc.params[2] & 0x3F) << 8);
    } else if (gdc.param_idx == 5) {
      gdc.d        = (int16_t)(gdc.params[3] | ((uint16_t)gdc.params[4] << 8));
    } else if (gdc.param_idx == 7) {
      gdc.d2       = (int16_t)(gdc.params[5] | ((uint16_t)gdc.params[6] << 8));
    } else if (gdc.param_idx == 9) {
      gdc.d1       = (int16_t)(gdc.params[7] | ((uint16_t)gdc.params[8] << 8));
    } else if (gdc.param_idx == 11) {
      gdc.dm       = gdc.params[9] | ((uint16_t)(gdc.params[10] & 0x3F) << 8);
    }
    return;
  }

  // CSRW (0x49): Schon nach 2 Bytes übernehmen (Cursor-Bewegung -> Bildschirm neu zeichnen!)
  if (cmd == 0x49) {
    if (gdc.param_idx == 2) {
      gdc.ead = gdc.params[0] | ((uint32_t)gdc.params[1] << 8);
      gdc.dad = 0x0001;
      vram_dirty = true;
    } else if (gdc.param_idx == 3) {
      gdc.ead |= ((uint32_t)(gdc.params[2] & 0x03) << 16);
      uint8_t dot = (gdc.params[2] >> 4) & 0x0F;
      gdc.dad = (1 << dot);
      vram_dirty = true;
    }
    return;
  }

  // PRAM (0x70..0x7F): Sofort bei jedem Byte schreiben (Startadresse / Scroll)
  if ((cmd & 0xF0) == 0x70) {
    int idx = (cmd & 0x0F) + (gdc.param_idx - 1);
    if (idx < 16) {
      gdc.pram[idx] = val;
      if (idx <= 1) gdc.cursor_hide_until_ms = millis() + 120; // Cursor beim Scrollen kurz ausblenden
      vram_dirty = true;
    }
    return;
  }

  if (gdc.param_need == 0) {
    if (cmd == 0x47) {
      gdc.pitch = gdc.params[0];
      if (gdc.pitch == 0) gdc.pitch = 40;
      vram_dirty = true;
    } else if (cmd == 0x4B) { // CSRFORM: Byte 0 Bit 7 = Cursor sichtbar (DC)
      gdc.cursor_on = (gdc.params[0] & 0x80) != 0;
      vram_dirty = true;
    } else if (cmd == 0x4A) {
      gdc.mask = gdc.params[0] | ((uint16_t)gdc.params[1] << 8);
    } else if ((cmd & 0xE4) == 0x20) {
      uint8_t type = (cmd >> 3) & 0x03;
      if (type == 0) {
        uint16_t w = gdc.params[0] | ((uint16_t)gdc.params[1] << 8);
        if (gdc.dc > 0) {
          uint32_t base = gdc.ead;
          for (uint16_t i = 0; i <= gdc.dc; i++) {
            gdcWriteWord(base + i, w);
          }
          gdc.ead = base + 1;
          gdc.dc = 0;
        } else {
          gdcWriteWord(gdc.ead, w);
          gdc.ead++;
        }
        gdc.param_idx = 0;
        gdc.param_need = 2;
      } else if (type == 2) {
        uint16_t saved_mask = gdc.mask;
        gdc.mask &= 0x00FF;
        gdcWriteWord(gdc.ead, gdc.params[0]);
        gdc.mask = saved_mask;
        gdc.param_idx = 0;
        gdc.param_need = 1;
      } else if (type == 3) {
        uint16_t saved_mask = gdc.mask;
        gdc.mask &= 0xFF00;
        gdcWriteWord(gdc.ead, (uint16_t)gdc.params[0] << 8);
        gdc.mask = saved_mask;
        gdc.ead++;
        gdc.param_idx = 0;
        gdc.param_need = 1;
      }
    }
  }
}


// --- SPEICHERZUGRIFFE (4-Slot-Banking über Port 0xA8) ---
int readByte(void *context, int address) {
  uint16_t addr = address & 0xFFFF;
  uint8_t  page = (addr >> 14) & 0x03;
  uint8_t  slot = (slot_reg >> (page * 2)) & 0x03;

  if (slot == 0) {
    if (addr < sizeof(a5105_sys_rom)) return a5105_sys_rom[addr];
    return 0xFF;
  }
  if (slot == 1) {
    if (addr >= 0x4000 && addr < 0x8000 && (addr - 0x4000) < sizeof(a5105_dse_rom)) {
      return a5105_dse_rom[addr - 0x4000];
    }
    return a5105_ram1 ? a5105_ram1[addr] : 0xFF;
  }
  if (slot == 2) return a5105_ram2 ? a5105_ram2[addr] : 0xFF;
  if (slot == 3) return a5105_ram3 ? a5105_ram3[addr] : 0xFF;
  return 0xFF;
}

void writeByte(void *context, int address, int value) {
  uint16_t addr = address & 0xFFFF;
  uint8_t  val  = value & 0xFF;
  uint8_t  page = (addr >> 14) & 0x03;
  uint8_t  slot = (slot_reg >> (page * 2)) & 0x03;

  if (slot == 1 && a5105_ram1) a5105_ram1[addr] = val;
  if (slot == 2 && a5105_ram2) a5105_ram2[addr] = val;
  if (slot == 3 && a5105_ram3) a5105_ram3[addr] = val;
}

int readWord(void *context, int address) {
  uint16_t addr = address & 0xFFFF;
  return readByte(context, addr) | (readByte(context, (uint16_t)(addr + 1)) << 8);
}
void writeWord(void *context, int address, int value) {
  writeByte(context, address, value & 0xFF);
  writeByte(context, (uint16_t)((address + 1) & 0xFFFF), (value >> 8) & 0xFF);
}
// --- SOUND (U8253 Kanal 0..2 -> GPIO 25) ---
void updateA5105Sound() {
  static uint32_t prev_freq = 0xFFFFFFFF;
  uint32_t freq = 0;

  // Kanal 1 oder 2 wird im A5105 für Tonausgabe genutzt (Basis-Takt ~1.875 MHz)
  if (ctc_reload[1] > 2) {
    uint32_t f = 1875000UL / ctc_reload[1];
    if (f >= 40 && f <= 12000) freq = f;
  }
  if (freq == prev_freq) return;
  prev_freq = freq;
  ledcWriteTone(0, freq);
}




uint32_t getA5105ImgOffset(uint8_t drv, uint8_t cyl, uint8_t head, uint8_t sec, uint8_t n) {
  uint32_t sec_size = 128UL << (n & 0x07); // N=2 -> 512 B, N=3 -> 1024 B
  uint32_t fsz = (drv < 2) ? a5105_disk_size[drv] : 819200UL;

  // 800 KB (819.200 B) = 5120 B/Spur-Seite (5x1024) | 720 KB (737.280 B) = 4608 B (9x512) | 640 KB = 4096 B
  uint32_t track_bytes = (fsz >= 780000UL) ? 5120UL : ((fsz >= 700000UL) ? 4608UL : 4096UL);
  uint32_t spt = track_bytes / sec_size;
  if (spt == 0) spt = 5;
  if (cyl >= 80) cyl = 79;
  if (head > 1)  head = 1;
  if (sec > spt && sec <= spt * 2) {
    sec -= spt;
    head = 1;
  }
  if (sec < 1) sec = 1;
  return (((uint32_t)cyl * 2 + head) * spt + (sec - 1)) * sec_size;
}

void fdcLoadSector(uint8_t drv, uint8_t cyl, uint8_t head, uint8_t sec, uint8_t n) {
  uint32_t sec_size = 128UL << (n & 0x07);
  if (sec_size > sizeof(fdc_buf)) sec_size = sizeof(fdc_buf);
  memset(fdc_buf, 0xE5, sizeof(fdc_buf));
  if (drv < 2 && a5105_disk_ok[drv]) {
    uint32_t off = getA5105ImgOffset(drv, cyl, head, sec, n);
    if (a5105_disk[drv].seek(off)) a5105_disk[drv].read(fdc_buf, sec_size);
  }
  fdc_buf_pos = 0;
  fdc_buf_len = (int)sec_size;
}

void fdcSaveSector(uint8_t drv, uint8_t cyl, uint8_t head, uint8_t sec, uint8_t n) {
  uint32_t sec_size = 128UL << (n & 0x07);
  if (sec_size > sizeof(fdc_buf)) sec_size = sizeof(fdc_buf);
  if (drv < 2 && a5105_disk_ok[drv]) {
    uint32_t off = getA5105ImgOffset(drv, cyl, head, sec, n);
    bool s_ok = a5105_disk[drv].seek(off);
    size_t written = a5105_disk[drv].write(fdc_buf, sec_size);
    a5105_disk[drv].flush();
    //Serial.printf("SD WRITE off=%u seek=%d written=%u/%u\n", (unsigned)off, (int)s_ok, (unsigned)written, (unsigned)sec_size);
  }
}

void fdcBuildResults(uint8_t st0, uint8_t c, uint8_t h, uint8_t r, uint8_t n, uint8_t st2 = 0x00) {
  fdc_results[0] = st0;
  fdc_results[1] = 0x00; // ST1
  fdc_results[2] = st2;  // ST2 (0x08 = Scan Equal Hit bei Verify!)
  fdc_results[3] = c;
  fdc_results[4] = h;
  fdc_results[5] = r;
  fdc_results[6] = n;
  fdc_res_idx  = 0;
  fdc_res_need = 7;
  fdc_mode     = 3;
}


// Hilfsfunktion: Nächsten Sektor bei Multi-Sektor / Multi-Track weiterschalten
bool fdcAdvanceSector() {
  uint8_t spt = (a5105_disk_size[fdc_active_drv] >= 780000UL) ? 5 : 9;
  uint8_t r   = fdc_params[4]; // Aktuelle Sektornummer (R)
  uint8_t eot = fdc_params[6]; // End-of-Track Sektornummer (EOT)

  if (r < eot) {
    fdc_params[4]++;
    return true;
  }
  // Multi-Track (Bit 7 im Command) & wir waren auf Head 0 -> weiter auf Head 1!
  if ((fdc_cmd & 0x80) && ((fdc_params[1] & 0x04) == 0)) {
    fdc_params[1] |= 0x04; // Head = 1
    fdc_params[3]  = 1;    // H = 1
    // Prüfen, ob Seite 1 bei 1 oder bei (spt + 1) beginnt:
    fdc_params[4]  = (eot > spt) ? (spt + 1) : 1;
    fdc_params[6]  = (eot > spt) ? (spt * 2) : spt;
    return true;
  }
  return false; // Transfer komplett fertig
}

// --- I/O-PORTS DES BIC A5105 ---
int readIO(void *context, int address) {
  uint8_t port = address & 0xFF;

  // 1. uPD765 FDC des BIC A5105: Port 0x88 = DSE Status (Index-Impuls), 0x40 = Main Status, 0x41 = Data FIFO
  if (port == 0x88) {
    uint8_t ret = 0x00;
    if (a5105_disk_ok[fdc_active_drv]) {
      static uint8_t idx_toggle = 0;
      idx_toggle ^= 0x01;
      uint8_t int_bit = fdc_seek_done ? 0x20 : 0x00;
      ret = 0x80 | int_bit | idx_toggle;
    }
    return ret;
  }

  if (port == 0x40) {
    if (fdc_mode == 0) return 0x80; // RQM=1, DIO=0
    if (fdc_mode == 1) return 0xF0; // RQM=1, DIO=1, EXM=1, CB=1
    if (fdc_mode == 2) return 0xB0; // RQM=1, DIO=0, EXM=1, CB=1
    if (fdc_mode == 3) return 0xD0; // RQM=1, DIO=1, CB=1
  }

  if (port == 0x41) {
    if (fdc_mode == 1) {
      // Falls Puffer voll, aber noch kein TC auf Port 0x48 kam -> nächsten Sektor nachladen!
      if (fdc_buf_pos >= fdc_buf_len) {
        if (fdcAdvanceSector()) {
          fdcLoadSector(fdc_active_drv, fdc_params[2], (fdc_params[1] >> 2) & 0x01, fdc_params[4], fdc_params[5]);
        } else {
          fdcBuildResults(fdc_params[1] & 0x07, fdc_params[2], fdc_params[3], fdc_params[4], fdc_params[5]);
          return fdc_results[fdc_res_idx++];
        }
      }
      return fdc_buf[fdc_buf_pos++];
    }
    if (fdc_mode == 3) {
      uint8_t b = fdc_results[fdc_res_idx++];
      if (fdc_res_idx >= fdc_res_need) fdc_mode = 0;
      return b;
    }
    return 0x00;
  }

  // 2. Drucker-Status (V.24 / PIO-Handshake)
  if (port == 0x89 || port == 0x92 || port == 0x93) {
    return 0x05; // Tx Ready + DSR Ready
  }

  // 3. NEC uPD7220 GDC: Lesen auf 0x98 = Statusregister, Lesen auf 0x99 = Daten-FIFO
  if (port == 0x98) {
    static uint8_t vsync_div = 0;
    uint8_t st = 0x04;
    if (gdc.fifo_r < gdc.fifo_w) st |= 0x01; // Data Ready (RDAT / CSRR)
    if ((++vsync_div & 0x08) != 0) st |= 0x20;
    return st;
  }

  if (port == 0x99) {
    if (gdc.fifo_r < gdc.fifo_w) {
      return gdc.fifo_out[gdc.fifo_r++];
    }
    return 0x00;
  }

  // 4. VIS-Status & 4-KB-Zeichengenerator (0x9A..0x9E)
  if (port == 0x9A) return vis_mode;
  if (port == 0x9B) return vis_color;
  if (port == 0x9C) {
    uint8_t b = vis_chargen[vis_cg_addr & 0x0FFF];
    vis_cg_addr++;
    return b;
  }
  if (port == 0x9D) return vis_mode;
  if (port == 0x9E) return (uint8_t)(vis_cg_addr >> 3);

  // 5. 8255 PPI: Port A (0xA8) = Slot-Register, Port B (0xA9) = Tastaturspalten, Port C (0xAA) = Zeilen
  if (port == 0xA8) return slot_reg;
  if (port == 0xA9) {
    uint8_t row = ppi_port_c & 0x0F;
    return (row < 11) ? key_matrix[row] : 0xFF;
  }
  if (port == 0xAA) return ppi_port_c;

  // 6. Joystick / Tastatur-Umschalter (0x90 / 0x91)
  if (port == 0x90) return 0xFF;
  if (port == 0x91) return 0xC0;

  // 7. U8253 CTC (Ports 0x80..0x82): Laufender Zählerwert
  if (port >= 0x80 && port <= 0x82) {
    return (uint8_t)(micros() >> 2);
  }

  // Soundchip Register lesen (Port 0xA2)
  if (port == 0xA2) {
    return psg_reg[psg_reg_sel & 0x0F];
  }


  return 0xFF;
}

void writeIO(void *context, int address, int value) {
  uint8_t port = address & 0xFF;
  uint8_t val  = value & 0xFF;


  // 1. DSE-Steuerlatch (Port 0x48): Bit 4 (0x10) = Terminal Count (TC)
  if (port == 0x48) {
    if ((val & 0x10) && (fdc_mode == 1 || fdc_mode == 2) && fdc_buf_pos > 0) {
      uint8_t base = fdc_cmd & 0x1F;
      uint8_t st2  = (base == 0x11 || base == 0x19 || base == 0x1D) ? 0x08 : 0x00;
      fdcBuildResults(fdc_params[1] & 0x07, fdc_params[2], fdc_params[3], fdc_params[4], fdc_params[5], st2);
    }
    return;
  }

  // 2. Fallback Port 0x88
  if (port == 0x88) {
    if (val & 0x01)      fdc_active_drv = 0;
    else if (val & 0x02) fdc_active_drv = 1;
    if ((val & 0x80) && (fdc_mode == 1 || fdc_mode == 2)) {
      fdcBuildResults(fdc_params[1] & 0x07, fdc_params[2], fdc_params[3], fdc_params[4], fdc_params[5]);
    }
    return;
  }

  // 3. uPD765 FDC Command / Parameter / Write-Data (Port 0x41)
  if (port == 0x41) {
    if (fdc_mode == 1) {
      if (fdc_buf_pos == 0) return;
      fdcBuildResults(fdc_params[1] & 0x07, fdc_params[2], fdc_params[3], fdc_params[4], fdc_params[5]);
      if (val == 0x00) return;
      fdc_mode = 0;
      fdc_param_need = 0;
    } else if (fdc_mode == 3 && val != 0x00) {
      fdc_mode = 0;
      fdc_param_need = 0;
    }

    if (fdc_mode == 0) {
      if (fdc_param_need == 0) {
        fdc_cmd = val;
        fdc_params[0] = val;
        fdc_param_idx = 1;
        uint8_t base = val & 0x1F;
        if (base == 0x08) { // SENSE INTERRUPT STATUS
          if (fdc_seek_done) {
            fdc_seek_done = false;
            fdc_results[0] = fdc_seek_st0;
            fdc_results[1] = fdc_cur_cyl[fdc_active_drv];
          } else {
            fdc_results[0] = 0x80;
            fdc_results[1] = 0x00;
          }
          fdc_res_idx = 0; fdc_res_need = 2; fdc_mode = 3;
        } else if (base == 0x03) {
          fdc_param_need = 2; // SPECIFY
        } else if (base == 0x04) {
          fdc_param_need = 1; // SENSE DRIVE STATUS
        } else if (base == 0x07) {
          fdc_param_need = 1; // RECALIBRATE
        } else if (base == 0x0A) {
          fdc_seek_done = false;
          fdc_param_need = 1; // READ ID
        } else if (base == 0x0F) {
          fdc_param_need = 2; // SEEK
        } else if (base == 0x06 || base == 0x0C || base == 0x05 || base == 0x09 ||
                   base == 0x11 || base == 0x19 || base == 0x1D) {
          fdc_seek_done = false;
          fdc_param_need = 8; // READ / WRITE / SCAN EQUAL (Verify 0x51!)
        } else if (base == 0x0D) {
          fdc_seek_done = false;
          fdc_param_need = 5; // FORMAT A TRACK
        } else {
          fdc_results[0] = 0x80; fdc_res_idx = 0; fdc_res_need = 1; fdc_mode = 3;
        }
      } else {
        fdc_params[fdc_param_idx++] = val;
        fdc_param_need--;
        if (fdc_param_need == 0) {
          uint8_t base = fdc_cmd & 0x1F;
          uint8_t d = fdc_params[1] & 0x01;
          uint8_t h = (fdc_params[1] >> 2) & 0x01;
          fdc_active_drv = d;

          if (base == 0x03) { // SPECIFY
            fdc_mode = 0;
          } else if (base == 0x04) { // SENSE DRIVE STATUS
            bool rdy = a5105_disk_ok[d];
            fdc_results[0] = (fdc_params[1] & 0x07) | (rdy ? 0x28 : 0x00) | ((fdc_cur_cyl[d] == 0) ? 0x10 : 0x00);
            fdc_res_idx = 0; fdc_res_need = 1; fdc_mode = 3;
          } else if (base == 0x07) { // RECALIBRATE
            fdc_cur_cyl[d] = 0;
            fdc_seek_done = true; fdc_seek_st0 = 0x20 | d;
            fdc_mode = 0;
          } else if (base == 0x0F) { // SEEK
            fdc_cur_cyl[d] = fdc_params[2];
            fdc_seek_done = true; fdc_seek_st0 = 0x20 | d;
            fdc_mode = 0;
          } else if (base == 0x0A) { // READ ID
            if (!a5105_disk_ok[d]) fdcBuildResults(0x48 | d, fdc_cur_cyl[d], h, 1, 3);
            else {
              uint8_t n_id = (a5105_disk_size[d] >= 780000UL) ? 3 : 2;
              fdcBuildResults(d, fdc_cur_cyl[d], h, 1, n_id);
            }
          } else if (base == 0x06 || base == 0x0C) { // READ DATA
            if (!a5105_disk_ok[d]) fdcBuildResults(0x48 | d, fdc_params[2], fdc_params[3], fdc_params[4], fdc_params[5]);
            else {
              fdcLoadSector(d, fdc_params[2], fdc_params[3], fdc_params[4], fdc_params[5]);
              fdc_mode = 1;
            }
          } else if (base == 0x05 || base == 0x09 || base == 0x11 || base == 0x19 || base == 0x1D) { // WRITE / SCAN
            if (!a5105_disk_ok[d]) fdcBuildResults(0x48 | d, fdc_params[2], fdc_params[3], fdc_params[4], fdc_params[5]);
            else {
              uint32_t sz = 128UL << (fdc_params[5] & 0x07);
              if (sz > sizeof(fdc_buf)) sz = sizeof(fdc_buf);
              fdc_buf_pos = 0; fdc_buf_len = (int)sz;
              fdc_mode = 2;
            }
          } else if (base == 0x0D) { // FORMAT A TRACK
            uint32_t sz = 128UL << (fdc_params[2] & 0x07);
            if (sz > sizeof(fdc_buf)) sz = sizeof(fdc_buf);
            memset(fdc_buf, fdc_params[5], sz);
            for (uint8_t s = 1; s <= fdc_params[3]; s++) fdcSaveSector(d, fdc_cur_cyl[d], h, s, fdc_params[2]);
            fdcBuildResults(d, fdc_cur_cyl[d], h, fdc_params[3], fdc_params[2]);
          }
        }
      }
    } else if (fdc_mode == 2) { // Execution Phase WRITE DATA & SCAN (Verify 0x51!)
      uint8_t base = fdc_cmd & 0x1F;
      uint8_t st2  = (base == 0x11 || base == 0x19 || base == 0x1D) ? 0x08 : 0x00;

      if (fdc_buf_pos >= fdc_buf_len) {
        if (fdcAdvanceSector()) {
          fdc_buf_pos = 0;
        } else {
          fdcBuildResults(fdc_params[1] & 0x07, fdc_params[2], fdc_params[3], fdc_params[4], fdc_params[5], st2);
          return;
        }
      }

      fdc_buf[fdc_buf_pos++] = val;

      if (fdc_buf_pos >= fdc_buf_len) {
        if (base == 0x05 || base == 0x09) {
          fdcSaveSector(fdc_active_drv, fdc_params[2], (fdc_params[1] >> 2) & 0x01, fdc_params[4], fdc_params[5]);
        }
      }
    }
    return;
  }

  // V.24 / IFSS Drucker-Ausgang (Bit-Banging auf Port 0x91 Bit 1 = TxD)
  if (port == 0x91) {

    return;
  }

  // Direkte Drucker-Ausgabe (über ROM-Hook 0xFE1F -> OUT (0x8F), A)
  if (port == 0x8F) {
    Serial.write(val);
    return;
  }

  // 4. NEC uPD7220 GDC Command (0x99) & Parameter (0x98)
  if (port == 0x99) {
    gdcHandleCommand(val);
    return;
  }
  if (port == 0x98) {
    gdcHandleParam(val);
    return;
  }

  // 5. VIS Steuer-, Farb- & 4-KB-Zeichengenerator-Register (0x9A..0x9E)
  if (port == 0x9A) {
    vis_mode   = val;
    vram_dirty = true;
    return;
  }
  static uint8_t cg_bank_bit = 1; // Merkt sich Bit 0 von Port 0x9D für den Zeichengenerator!

  if (port == 0x9D) {
    cg_bank_bit = val & 0x01; // Immer für Port 0x9E merken!
    uint16_t cur_pram = gdc.pram[0] | ((uint16_t)gdc.pram[1] << 8);
    if (cur_pram < 0x4000 || (val & 0x10) == 0) {
      vis_mode = val;
    }
    uint16_t bank_offset = cg_bank_bit ? 0x0800 : 0x0000;
    vis_cg_addr = bank_offset | (vis_cg_addr & 0x07FF);
    vram_dirty = true;
    return;
  }
  if (port == 0x9B) {
    vis_color  = val;
    vram_dirty = true;
    return;
  }
  if (port == 0x9E) {
    uint16_t bank_offset = cg_bank_bit ? 0x0800 : 0x0000; // Nutzt cg_bank_bit statt vis_mode!
    vis_cg_addr = bank_offset | ((uint16_t)val << 3);
    return;
  }


  if (port == 0x9C) {
    uint16_t addr = vis_cg_addr & 0x0FFF;
    vis_chargen[addr] = val;
    if (addr >= 0x0800 && (vis_mode & 0x10) == 0) {
      // System-Boot: Standardzeichensatz in Bank 0 spiegeln
      vis_chargen[addr & 0x07FF] = val;
    } else if ((vis_mode & 0x10) != 0) {
      // BLOAD "...", Z: Nachgeladenen Zeichensatz sofort in beiden Bänken aktivieren!
      vis_chargen[addr ^ 0x0800] = val;
    }
    vis_cg_addr++;
    vram_dirty = true;
    return;
  }


  // Soundchip des BIC A5105 (Port 0xA0 = Register-Adresse, Port 0xA1 = Register-Daten)
  if (port == 0xA0) {
    psg_reg_sel = val & 0x0F;
    return;
  }
  if (port == 0xA1) {
    psg_reg[psg_reg_sel] = val;
    if (psg_reg_sel == 13) resetA5105Envelope(); // Schreiben auf Reg 13 startet die Hüllkurve neu!
    return;
  }

  // 6. 8255 PPI (Ports 0xA8..0xAB)
  if (port == 0xA8) {
    slot_reg = val;
    return;
  }
  if (port == 0xAA) {
    ppi_port_c = val;
    return;
  }
  if (port == 0xAB) {
    if ((val & 0x80) == 0) {
      uint8_t bit = (val >> 1) & 0x07;
      if (val & 0x01) ppi_port_c |= (1 << bit);
      else            ppi_port_c &= ~(1 << bit);
    } else {
      ppi_ctrl = val;
    }
    return;
  }

  // 7. U8253 Timer / Sound (Ports 0x80..0x83)
  if (port >= 0x80 && port <= 0x82) {
    int ch = port & 0x03;
    if (!ctc_msb[ch]) {
      ctc_reload[ch] = (ctc_reload[ch] & 0xFF00) | val;
      if ((ctc_ctrl[ch] & 0x30) == 0x30) ctc_msb[ch] = true;
    } else {
      ctc_reload[ch] = (ctc_reload[ch] & 0x00FF) | ((uint16_t)val << 8);
      ctc_msb[ch] = false;
    }
    if (ch == 1) updateA5105Sound();
    return;
  }
  if (port == 0x83) {
    int ch = (val >> 6) & 0x03;
    if (ch < 3) {
      ctc_ctrl[ch] = val;
      ctc_msb[ch]  = ((val & 0x30) == 0x20);
    }
    return;
  }

}

// --- VIS 640x200x16 VIDEO-RENDERER (aus 128 KB uPD7220 VRAM) ---
void renderA5105Screen() {
  if (!gdc_vram) return;

  static bool prev_blink_off  = false;
  static bool prev_osd_active = false;
  static bool prev_show_cur   = true;

  uint32_t now_ms    = millis();
  bool blink_off     = ((now_ms / 400) % 2) == 1;
  bool osd_active    = (osd_until_ms != 0 && now_ms <= osd_until_ms && osd_text[0] != '\0');
  bool show_cursor   = gdc.cursor_on && (now_ms > gdc.cursor_hide_until_ms);

  if (!vram_dirty && blink_off == prev_blink_off && osd_active == prev_osd_active && show_cursor == prev_show_cur) {
    return; // Bild unverändert -> 0 us VGA-Rechenzeit!
  }
  vram_dirty      = false;
  prev_blink_off  = blink_off;
  prev_osd_active = osd_active;
  prev_show_cur   = show_cursor;

  uint32_t pram_start = gdc.pram[0] | ((uint32_t)gdc.pram[1] << 8);
  bool gfx_mode  = (pram_start >= 0x4000);

  if (!gfx_mode) {
    const uint8_t* font = &vis_chargen[(vis_mode & 0x02) ? 0x0000 : 0x0800];
    bool mode_80 = ((vis_mode & 0x01) != 0) || (gdc.pitch >= 80);
    int cols = mode_80 ? 80 : 40;
    uint16_t cur_ead = gdc.ead & 0xFFFF;
    uint32_t main_ead = (gdc.pram[0] | ((uint32_t)gdc.pram[1] << 8)) & 0x3C00;

    // Prüfen, ob in der 25. Hauptzeile (row 24) eigener Text steht (z.B. nach KEY OFF / WINDOW 0,24)
    uint32_t row24_ead = (main_ead + 24 * cols) & 0xFFFF;
    bool has_row24_text = false;
    for (int c = 0; c < cols; c++) {
      uint8_t ch = gdc_vram[(row24_ead + c) & 0xFFFF] & 0xFF;
      if (ch != 0x00 && ch != 0x20) {
        has_row24_text = true;
        break;
      }
    }
    bool key_line_on = !has_row24_text && ((gdc_vram[0xFF40] & 0xFF) != 0);
    int  text_rows   = key_line_on ? 24 : 25;

    for (int row = 0; row < text_rows; row++) {
      uint32_t row_ead = (main_ead + (uint32_t)row * cols) & 0xFFFF;
      for (int gy = 0; gy < 8; gy++) {
        int y = (row << 3) + gy;
        if (y >= 200) continue;
        uint8_t* line = DisplayController.getScanline(y);

        for (int col = 0; col < cols; col++) {
          uint16_t v_addr = (row_ead + col) & 0xFFFF;
          uint16_t cell   = gdc_vram[v_addr];
          uint8_t  ch     = cell & 0xFF;
          uint8_t  attr   = (cell >> 8) & 0xFF;

          uint8_t fg = vis_palette[attr & 0x0F];
          uint8_t bg = vis_palette[(attr >> 5) & 0x07];
          if ((attr & 0x10) && blink_off) fg = bg;
          if (fg == bg && attr == 0) {
            fg = 15;
            bg = 0;
          }

          uint8_t bits = font[(ch << 3) + gy];
          if (show_cursor && v_addr == cur_ead) bits ^= 0xFF;

          if (!mode_80) {
            int dst = col * 8;
            for (int b = 0; b < 8; b++) {
              uint8_t c = (bits & (0x01 << b)) ? fg : bg;
              line[dst + b] = (c << 4) | c;
            }
          } else {
            int dst = col * 4;
            uint8_t p0 = (bits & 0x01) ? fg : bg, p1 = (bits & 0x02) ? fg : bg;
            uint8_t p2 = (bits & 0x04) ? fg : bg, p3 = (bits & 0x08) ? fg : bg;
            uint8_t p4 = (bits & 0x10) ? fg : bg, p5 = (bits & 0x20) ? fg : bg;
            uint8_t p6 = (bits & 0x40) ? fg : bg, p7 = (bits & 0x80) ? fg : bg;
            line[dst + 0] = (p0 << 4) | p1;
            line[dst + 1] = (p2 << 4) | p3;
            line[dst + 2] = (p4 << 4) | p5;
            line[dst + 3] = (p6 << 4) | p7;
          }
        }
      }
    }

    if (key_line_on) {
      uint32_t fn_ead = ((key_matrix[6] & 0x01) == 0) ? 0xFF90 : 0xFF40;
      for (int gy = 0; gy < 8; gy++) {
        int y = (24 << 3) + gy;
        if (y >= 200) continue;
        uint8_t* line = DisplayController.getScanline(y);
        for (int col = 0; col < 40; col++) {
          uint16_t cell = gdc_vram[(fn_ead + col) & 0xFFFF];
          uint8_t  ch   = cell & 0xFF;
          uint8_t  attr = (cell >> 8) & 0xFF;

          uint8_t fg = vis_palette[attr & 0x0F];
          uint8_t bg = vis_palette[(attr >> 5) & 0x07];
          if (fg == bg && attr == 0) {
            fg = 15;
            bg = 0;
          }

          uint8_t bits = font[(ch << 3) + gy];
          int dst = col * 8;
          for (int b = 0; b < 8; b++) {
            uint8_t c = (bits & (0x01 << b)) ? fg : bg;
            line[dst + b] = (c << 4) | c;
          }
        }
      }
    }
  } else {
    uint32_t start_ead = gdc.pram[0] | ((uint32_t)gdc.pram[1] << 8);
    if (start_ead < 0x4000) start_ead = 0x4000;

    bool mode_hires = (gdc.pitch >= 80) && ((vis_mode & 0x01) != 0); // SCREEN 3: 640x200 (pitch=80 + Bit 0=1)
    bool mode_16col = (gdc.pitch >= 80) && !mode_hires;              // SCREEN 5: 320x200x16 (pitch=80 + Bit 0=0)

    static const uint8_t pal4[4] = {
      0,  // Farbe 0: Schwarz
      10, // Farbe 1: Hellgrün
      9,  // Farbe 2: Hellrot
      11  // Farbe 3: Hellgelb
    };

    for (int y = 0; y < 200; y++) {
      uint8_t* line = DisplayController.getScanline(y);

      if (mode_16col) {
        // SCREEN 5: 320x200, 16 Farben (4 Pixel/Wort)
        uint32_t row_ead = start_ead + (uint32_t)y * 80;
        for (int w = 0; w < 80; w++) {
          uint16_t cell = gdc_vram[(row_ead + w) & 0xFFFF];
          int dst = w * 4;
          for (int p = 0; p < 4; p++) {
            uint8_t c = ((cell >> p) & 1)
                        | (((cell >> (p + 4)) & 1) << 1)
                        | (((cell >> (p + 8)) & 1) << 2)
                        | (((cell >> (p + 12)) & 1) << 3);
            uint8_t pal = vis_palette[c];
            line[dst + p] = (pal << 4) | pal;
          }
        }
      } else if (!mode_hires) {
        // SCREEN 2: 320x200, 4 Farben (8 Pixel/Wort)
        uint32_t row_ead = start_ead + (uint32_t)y * 40;
        for (int w = 0; w < 40; w++) {
          uint16_t cell = gdc_vram[(row_ead + w) & 0xFFFF];
          int dst = w * 8;
          for (int p = 0; p < 8; p++) {
            uint8_t c2 = ((cell >> p) & 1) | (((cell >> (p + 8)) & 1) << 1);
            uint8_t pal = pal4[c2];
            line[dst + p] = (pal << 4) | pal;
          }
        }
      } else {
        // SCREEN 3: 640x200, 4 Farben (8 Pixel/Wort)
        uint32_t row_ead = start_ead + (uint32_t)y * 80;
        for (int w = 0; w < 80; w++) {
          uint16_t cell = gdc_vram[(row_ead + w) & 0xFFFF];
          int dst = w * 4;
          for (int p = 0; p < 4; p++) {
            int b0 = p * 2;
            int b1 = b0 + 1;
            uint8_t c2_left  = ((cell >> b0) & 1) | (((cell >> (b0 + 8)) & 1) << 1);
            uint8_t c2_right = ((cell >> b1) & 1) | (((cell >> (b1 + 8)) & 1) << 1);
            line[dst + p] = (pal4[c2_left] << 4) | pal4[c2_right];
          }
        }
      }
    }
  }
  drawA5105OSD();
}




void setup() {
  Serial.begin(115200);
  initA5105Audio();

  memset(key_matrix, 0xFF, sizeof(key_matrix));
  // 64 KB Haupt-RAM & 128 KB Video-RAM (uPD7220) reservieren
  if (psramFound()) {
    a5105_ram1 = (uint8_t*)ps_malloc(0x10000);
    a5105_ram2 = (uint8_t*)ps_malloc(0x10000);
    a5105_ram3 = (uint8_t*)ps_malloc(0x10000);
    gdc_vram   = (uint16_t*)ps_malloc(0x20000);
  }
  if (!a5105_ram1) a5105_ram1 = (uint8_t*)malloc(0x10000);
  if (!a5105_ram2) a5105_ram2 = (uint8_t*)malloc(0x10000);
  if (!a5105_ram3) a5105_ram3 = (uint8_t*)malloc(0x10000);
  if (!gdc_vram)   gdc_vram   = (uint16_t*)malloc(0x20000);

  if (a5105_ram1) memset(a5105_ram1, 0x00, 0x10000);
  if (a5105_ram2) memset(a5105_ram2, 0x00, 0x10000);
  if (a5105_ram3) memset(a5105_ram3, 0x00, 0x10000);
  if (gdc_vram)   memset(gdc_vram,   0x00, 0x20000);


  Keyboard.begin(GPIO_NUM_33, GPIO_NUM_32);
  PS2Controller.keyboard()->setLayout(&fabgl::GermanLayout);
  DisplayController.begin();
  DisplayController.setResolution(VGA_640x200_70HzRetro);//VGA_640x200_70Hz);
  for (int y = 0; y < 200; y++) {
    memset(DisplayController.getScanline(y), 0x00, 320);
  }
  sdSPI.begin(SD_SCK_PIN, SD_MISO_PIN, SD_MOSI_PIN, SD_CS_PIN);
  if (SD.begin(SD_CS_PIN, sdSPI)) {
    sd_ready = true;
    Serial.println("SD-Karte bereit.");
  }
  //mountA5105Disk(0, "BIC_SYS.img", false); // Systemdiskette A: beim Start einlegen!
  restoreA5105DriveConfig();

  // Nach Reset liegt Slot 0 (40 KB System-ROM) in allen 4 Pages
  slot_reg = 0x00;
  cpu.setCallbacks(nullptr, readByte, writeByte, readWord, writeWord, readIO, writeIO);
  cpu.reset();
}


void loop() {
  auto kb = PS2Controller.keyboard();
  static fabgl::VirtualKey last_vk = fabgl::VK_NONE;
  static bool last_down = false;

  while (kb && kb->virtualKeyAvailable()) {
    bool down;
    auto vk = kb->getNextVirtualKey(&down);



    // F9: Integrierten Hex-Monitor ein-/ausschalten (hält Z80-CPU sofort an!)
    if (down && vk == fabgl::VK_F9) {
      hex_mon_active = !hex_mon_active;
      hex_mon_dirty  = true;
      uint8_t fill   = hex_mon_active ? 0x44 : 0x00;
      for (int y = 0; y < 200; y++) memset(DisplayController.getScanline(y), fill, 320);
      continue;
    }

    // Navigation & Einzelschritt, solange der Hex-Monitor aktiv ist
    if (hex_mon_active) {
      if (!down) continue;
      if (vk == fabgl::VK_ESCAPE) {
        hex_mon_active = false;
        vram_dirty     = true;
        for (int y = 0; y < 200; y++) memset(DisplayController.getScanline(y), 0x00, 320);
        continue;
      }
      if (vk == fabgl::VK_UP)                          {
        hex_mon_addr -= 0x0010;
        hex_mon_dirty = true;
      }
      else if (vk == fabgl::VK_DOWN)                   {
        hex_mon_addr += 0x0010;
        hex_mon_dirty = true;
      }
      else if (vk == fabgl::VK_PAGEUP)                 {
        hex_mon_addr -= 0x0100;
        hex_mon_dirty = true;
      }
      else if (vk == fabgl::VK_PAGEDOWN)               {
        hex_mon_addr += 0x0100;
        hex_mon_dirty = true;
      }
      else if (vk == fabgl::VK_v || vk == fabgl::VK_V) {
        hex_mon_view ^= 1;
        hex_mon_dirty = true;
      }
      else if (vk == fabgl::VK_0)                      {
        hex_mon_addr = 0x0000;
        hex_mon_dirty = true;
      }
      else if (vk == fabgl::VK_1)                      {
        hex_mon_addr = 0x1790;
        hex_mon_dirty = true;
      }
      else if (vk == fabgl::VK_4)                      {
        hex_mon_addr = 0x4740;
        hex_mon_dirty = true;
      }
      else if (vk == fabgl::VK_8)                      {
        hex_mon_addr = 0x8000;
        hex_mon_dirty = true;
      }
      else if (vk == fabgl::VK_f || vk == fabgl::VK_F) {
        hex_mon_addr = 0xFD00;
        hex_mon_dirty = true;
      }
      else if (vk == fabgl::VK_SPACE)                  {
        cpu.step();
        hex_mon_dirty = true;
      }
      continue;
    }



    if (down && vk == fabgl::VK_F7) {
      cpm_ws_arrows = !cpm_ws_arrows;
      showA5105OSD(cpm_ws_arrows ? "Pfeiltasten: CP/M " : "Pfeiltasten: BIC");
      continue;
    }

    // F8: Turbo-Modus (7,5 MHz <-> 3,75 MHz Originaltakt)
    if (down && vk == fabgl::VK_F8) {
      turbo_mode = !turbo_mode;
      showA5105OSD(turbo_mode ? "CPU-Takt: TURBO (7.5 MHz)" : "CPU-Takt: ORIGINAL (3.75 MHz)");
      continue;
    }

    // F10: System-Reset
    if (down && vk == fabgl::VK_F10) {
      slot_reg = 0x00;
      fdc_motor_ready_ms = 0;

      memset(key_matrix, 0xFF, sizeof(key_matrix));
      if (gdc_vram) memset(gdc_vram, 0x00, 0x20000);
      cpu.reset();
      continue;
    }


    // F11 im Grafikmodus: Schaltet live zwischen SCREEN 5 (16F), SCREEN 3 (640px) und SCREEN 2 (4F) um!
    uint32_t cur_pram = gdc.pram[0] | ((uint32_t)gdc.pram[1] << 8);
    if (down && vk == fabgl::VK_F11 && cur_pram >= 0x4000) {
      if (gdc.pitch == 80 && (vis_mode & 0x01) == 0) {
        gdc.pitch = 80; vis_mode = 0x11; // -> SCREEN 3 (640x200, 4 Farben)
        showA5105OSD("Grafikmodus: SCREEN 3 (640x200, 4 Farben)");
      } else if (gdc.pitch == 80 && (vis_mode & 0x01) != 0) {
        gdc.pitch = 40; vis_mode = 0x12; // -> SCREEN 2 (320x200, 4 Farben)
        showA5105OSD("Grafikmodus: SCREEN 2 (320x200, 4 Farben)");
      } else {
        gdc.pitch = 80; vis_mode = 0x10; // -> SCREEN 5 (320x200, 16 Farben)
        showA5105OSD("Grafikmodus: SCREEN 5 (320x200, 16 Farben)");
      }
      vram_dirty = true;
      continue;
    }

    // F12: SD-Karten-Dateimanager öffnen/schließen
    if (down && vk == fabgl::VK_F12) {
      sd_menu_active = !sd_menu_active;
      img_view_active = false;
      if (sd_menu_active) {
        scanA5105SDFiles();
        sd_menu_dirty = true;
      }
      continue;
    }

    if (sd_menu_active) {
      if (!down) continue;

      // 1. Namenseingabe beim Speichern / Neu-Anlegen (.BAS, .SCR, .BMP, .IMG)
      if (sd_save_prompt) {
        if (vk == fabgl::VK_ESCAPE) {
          sd_save_prompt = false;
          sd_menu_dirty  = true;
        } else if (vk == fabgl::VK_BACKSPACE && sd_save_name.length() > 0) {
          sd_save_name.remove(sd_save_name.length() - 1);
          sd_menu_dirty = true;
        } else if (vk == fabgl::VK_RETURN || vk == fabgl::VK_KP_ENTER) {
          sd_save_prompt = false;
          sd_menu_active = false;
          if      (sd_save_mode == 1) saveA5105SCR(sd_save_name);
          else if (sd_save_mode == 2) saveA5105BMP(sd_save_name);
          else if (sd_save_mode == 3) createBlankA5105Image(sd_save_name);
          else                        startSaveA5105File(sd_save_name);
        } else {
          int asc = kb->virtualKeyToASCII(vk);
          if ((asc >= '0' && asc <= '9') || (asc >= 'A' && asc <= 'Z') ||
              (asc >= 'a' && asc <= 'z') || asc == '_' || asc == '-' || asc == '.') {
            if (sd_save_name.length() < 12) {
              sd_save_name += (char)toupper(asc);
              sd_menu_dirty = true;
            }
          }
        }
        continue;
      }

      if (img_view_active) {
        if (img_del_confirm) {
          if (vk == fabgl::VK_j || vk == fabgl::VK_J || vk == fabgl::VK_y || vk == fabgl::VK_Y) {
            img_del_confirm = false;
            int prev_sel = img_menu_sel;
            if (deleteFileFromA5105Image(img_menu_sel)) {
              scanA5105ImageFiles();
              if (prev_sel >= img_file_count && img_file_count > 0) img_menu_sel = img_file_count - 1;
              else if (img_file_count > 0) img_menu_sel = prev_sel;
            }
            sd_menu_dirty = true;
          } else if (vk == fabgl::VK_n || vk == fabgl::VK_N || vk == fabgl::VK_ESCAPE) {
            img_del_confirm = false;
            sd_menu_dirty   = true;
          }
          continue;
        }

        if (vk == fabgl::VK_ESCAPE || vk == fabgl::VK_x || vk == fabgl::VK_X) {
          img_view_active = false;
          scanA5105SDFiles(); // SD-Liste aktualisieren, falls gerade exportiert wurde
          sd_menu_dirty = true;
        } else if (vk == fabgl::VK_UP && img_menu_sel > 0) {
          img_menu_sel--;
          sd_menu_dirty = true;
        } else if (vk == fabgl::VK_DOWN && img_menu_sel < img_file_count - 1) {
          img_menu_sel++;
          sd_menu_dirty = true;
        } else if (vk == fabgl::VK_DELETE && img_file_count > 0) {
          int prev_sel = img_menu_sel;
          img_del_confirm = true;
          sd_menu_dirty   = true;
          if (deleteFileFromA5105Image(img_menu_sel)) {
            scanA5105ImageFiles();
            if (prev_sel >= img_file_count && img_file_count > 0) img_menu_sel = img_file_count - 1;
            else if (img_file_count > 0) img_menu_sel = prev_sel;
            sd_menu_dirty = true;
          }
        } else if ((vk == fabgl::VK_RETURN || vk == fabgl::VK_KP_ENTER) && img_file_count > 0) {
          exportFileFromA5105Image(img_menu_sel);
          img_view_active = false;
          sd_menu_active  = false;
          vram_dirty      = true;
        }
        continue;
      }

      // 2. Normale Navigation & Laufwerkssteuerung im SD-Karten-Menü
      if (vk == fabgl::VK_ESCAPE) {
        sd_menu_active = false;
      } else if (vk == fabgl::VK_1 || vk == fabgl::VK_e || vk == fabgl::VK_E) {
        ejectA5105Disk(0, true);
        sd_menu_dirty = true;
      } else if (vk == fabgl::VK_0) {
        ejectA5105Disk(1, true);
        sd_menu_dirty = true;
      } else if (vk == fabgl::VK_2 && sd_file_count > 0) {
        String chosen = sd_files[sd_menu_sel];
        String up = chosen;
        up.toUpperCase();
        if (up.endsWith(".IMG") || up.endsWith(".DSK")) {
          mountA5105Disk(1, chosen, true);
          sd_menu_dirty = true;
        } else {
          showA5105OSD("Nur .IMG / .DSK fuer Laufwerk B:!");
        }
      } else if ((vk == fabgl::VK_i || vk == fabgl::VK_I) && sd_file_count > 0) {
        String chosen = sd_files[sd_menu_sel];
        String up = chosen;
        up.toUpperCase();
        if (!up.endsWith(".IMG") && !up.endsWith(".DSK")) {
          sd_menu_active = false;
          importFileToA5105Image(chosen);
        } else showA5105OSD("Images selbst nicht importierbar!");
      } else if ((vk == fabgl::VK_a || vk == fabgl::VK_A) && sd_file_count > 0) {
        sd_menu_active = false;
        vram_dirty     = true;
        importAllFilesToA5105Image();
      } else if (vk == fabgl::VK_n || vk == fabgl::VK_N) {
        sd_save_mode   = 3;
        sd_save_prompt = true;
        sd_save_name   = "";
        sd_menu_dirty  = true;
      } else if (vk == fabgl::VK_x || vk == fabgl::VK_X) {
        scanA5105ImageFiles();
        img_view_active = true;
        sd_menu_dirty   = true;
      } else if (vk == fabgl::VK_s || vk == fabgl::VK_S) {
        sd_save_mode   = 0;
        sd_save_prompt = true;
        sd_save_name   = "";
        sd_menu_dirty  = true;
      } else if (vk == fabgl::VK_g || vk == fabgl::VK_G) {
        sd_save_mode   = 1;
        sd_save_prompt = true;
        sd_save_name   = "";
        sd_menu_dirty  = true;
      } else if (vk == fabgl::VK_b || vk == fabgl::VK_B) {
        sd_save_mode   = 2;
        sd_save_prompt = true;
        sd_save_name   = "";
        sd_menu_dirty  = true;
      } else if (vk == fabgl::VK_UP && sd_menu_sel > 0) {
        sd_menu_sel--;
        sd_menu_dirty = true;
      } else if (vk == fabgl::VK_DOWN && sd_menu_sel < sd_file_count - 1) {
        sd_menu_sel++;
        sd_menu_dirty = true;
      } else if ((vk == fabgl::VK_RETURN || vk == fabgl::VK_KP_ENTER) && sd_file_count > 0) {
        String chosen = sd_files[sd_menu_sel];
        sd_menu_active = false;
        startLoadA5105File(chosen);
      }
      continue;
    }

    // Reguläre A5105-Tastaturmatrix aktualisieren
    int ascii = kb->virtualKeyToASCII(vk);
    updateA5105KeyMatrix(vk, ascii, down);
  }

  // Bei aktivem Hex-Monitor steht die CPU komplett still und zeichnet nur bei Bedarf neu
  if (hex_mon_active) {
    if (hex_mon_dirty) {
      hex_mon_dirty = false;
      renderA5105HexMonitor();
    }
    return;
  }


  if (sd_menu_active) {
    if (sd_menu_dirty) {
      sd_menu_dirty = false;
      renderA5105SDMenu();
    }
    return;
  }

  // Exakte 50-Hz-Taktung (75.000 Z80-Takte pro 20 ms = 3,75 MHz Originaltakt)
  static uint32_t last_us = micros();
  static int cycle_debt = 0;
  uint32_t now_us = micros();

  if ((uint32_t)(now_us - last_us) >= 20000) {
    last_us += 20000;
    if ((uint32_t)(now_us - last_us) > 60000) last_us = now_us;

    processA5105AutoTyper();
    if (sd_saving_active && (millis() - sd_save_last_ms > 350)) {
      sd_saving_active = false;
      sd_save_file.close();
    }
    uint32_t t0 = micros();
    int target_cycles = (turbo_mode || autotype_active) ? 150000 : 75000;
    int cycles = cycle_debt;
    while (cycles < target_cycles) {
      int c = cpu.step();
      cycles += c;
      total_z80_cycles += c;
    }
    cycle_debt = cycles - target_cycles;
    uint32_t t_cpu = micros() - t0;
    // 25-Hz-System-Timer-Interrupt (I=0xFD, Vektor 0x44 -> 0xFCD6)
    static bool half_tick = false;
    half_tick = !half_tick;
    if (half_tick && cpu.getIFF1()) {
      cpu.IRQ(0x44);
    }

    /*
        uint32_t t1 = micros();
        renderA5105Screen();
        uint32_t t_vga = micros() - t1;

            static uint32_t perf_ms = 0;
            if (millis() - perf_ms > 2000) {
              perf_ms = millis();
              uint32_t t_total = t_cpu + t_vga;
              float max_mhz = (t_total > 0) ? ((float)(target_cycles - cycle_debt) / (float)t_total) : 0.0f;
              Serial.printf("PERF: CPU=%4lu us | VGA=%4lu us | Gesamt=%4lu / 20000 us | Max-Speed=%.2f MHz\n",
                            t_cpu, t_vga, t_total, max_mhz);
            }
    */

    // Drucker-Hook 0xFE1F auf OUT (0x8F), A; RET setzen (sobald ROM ihn initialisiert hat)
    if (a5105_ram2 && a5105_ram2[0xFE1F] == 0xC9) {
      a5105_ram2[0xFE1F] = 0xD3; // OUT (0x8F), A
      a5105_ram2[0xFE20] = 0x8F;
      a5105_ram2[0xFE21] = 0xC9; // RET
    }



    renderA5105Screen();
  }
}
