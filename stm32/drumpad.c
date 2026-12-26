/**
  ******************************************************************************
  * @file    BSP/CM7/Src/drumpad.c
  * @brief   Standalone drum module for STM32H747I-DISCO.
  *
  *          Nine drum voices drawn as a drum kit, fourteen kits from acoustic
  *          to FM and industrial, a sample accurate metronome, line-in
  *          play-along, and two ways to play:
  *
  *            - the touchscreen
  *            - MIDI in on UART8 (Arduino header D0 / PJ9) at 31250 baud,
  *              where the Mega trigger board plugs in
  *
  *          A menu leads to pages with finger sized buttons: the kit to play,
  *          lessons with a backing band, looper, metronome, kits and sound
  *          settings. The screen speaks Estonian.
  *
  *          Audio out is CN11 (green jack), line in is CN10 (blue).
  *          main() calls DrumPad_demo() and it never returns.
  *
  *          WIRING: the Discovery's I/Os are 3.3 V and NOT 5 V tolerant
  *          (UM2411). The Mega's TX needs a divider - see MidiIn_Init().
  *
  *          Kits are parameter sets, not stored samples: changing kit
  *          re-synthesises the whole pool in a few milliseconds and costs no
  *          extra RAM, which is how fourteen kits fit in 512 KB of SRAM.
  *
  *          Mixing runs inside the SAI DMA interrupt, so redrawing the screen
  *          cannot starve the audio buffer. Voices carry a sub-block start
  *          offset, which makes the metronome sample accurate rather than
  *          quantised to the 2.67 ms block.
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include <string.h>
#include <stdio.h>
#include <math.h>

/* Private defines -----------------------------------------------------------*/
#define DRUM_SR          48000U
#define DRUM_BLOCK         128U                    /* frames per half buffer   */
#define DRUM_FRAMES      (DRUM_BLOCK * 2U)
#define DRUM_BUF_BYTES   (DRUM_FRAMES * 2U * 2U)   /* stereo, 16-bit           */
#define DRUM_VOICES         20U
#define NUM_PADS            11U      /* sample slots: 9 on screen + 2 rims   */
#define NUM_GRID             9U      /* how many of those are drawn          */
#define IN_RING_BLOCKS       4U
#define SIN_LUT_SIZE       256U
#define MIDI_BAUD        31250U
#define NO_PAD            0xFFU
#define JOY_DEBOUNCE_MS    150U      /* joystick EXTI is rising-edge only      */
#define TOUCH_LOCK_MS       45U      /* per-pad retrigger lockout              */
#define TOUCH_RELEASE_POLLS  2U      /* ignore single-poll dropouts            */
#define TOUCH_CONFIRM_PX    25U      /* a contact must repeat within this box  */
#define TOUCH_STUCK_MS    1500U      /* longer than this is not a drum hit     */
#define LOOP_MAX_EVT       512U      /* hits per loop; 4 KB of table           */

/* Sample lengths in frames */
#define KICK_LEN     15360U   /* 0.320 s */
#define SNARE_LEN    12480U   /* 0.260 s */
#define HATC_LEN      3360U   /* 0.070 s */
#define HATO_LEN     16320U   /* 0.340 s */
#define TOM1_LEN     14400U   /* 0.300 s */
#define TOM2_LEN     17280U   /* 0.360 s */
#define TOM3_LEN     20160U   /* 0.420 s */
#define CRASH_LEN    33600U   /* 0.700 s */
#define RIDE_LEN     36000U   /* 0.750 s */
#define CLICKHI_LEN   2160U   /* 0.045 s */
#define CLICKLO_LEN   2160U   /* 0.045 s */
#define STICK_LEN     4320U   /* 0.090 s, snare cross-stick */
#define RIMSH_LEN    10560U   /* 0.220 s, tom rimshot       */
#define POOL_FRAMES 188160U   /* 376320 bytes, AXI SRAM at 0x24000000 */

enum { PAD_KICK = 0, PAD_SNARE, PAD_HATC, PAD_HATO,
       PAD_TOM1, PAD_TOM2, PAD_TOM3, PAD_CRASH, PAD_RIDE,
       /* rim voices: played from MIDI, not drawn on the grid */
       PAD_STICK, PAD_RIMSH };

/* Private types -------------------------------------------------------------*/
typedef struct {
  const char *name;
  int16_t    *data;
  uint32_t    len;
  uint32_t    color;
  volatile uint32_t hit_at;    /* tick of the last hit, set from interrupts too */
  volatile uint8_t  hit_vel;   /* its strength; 0 = never hit */
  uint8_t     drawn_hot;       /* still animating */
  uint32_t    drawn_at;        /* the hit_at that is on screen */
  int32_t     drawn_tick;
  uint32_t    lock_until;
} Pad_t;

/* The looper stores hits, not audio: a few KB instead of megabytes, and the
   loop re-renders through whatever kit is selected when it plays back. */
typedef struct {
  uint32_t frame;           /* position within the loop, in samples */
  uint8_t  snd;             /* which sample plays */
  uint8_t  flash;           /* which grid pad lights up */
  uint8_t  vel;
} LoopEvt_t;

enum { LOOP_OFF = 0, LOOP_ARM, LOOP_REC, LOOP_PLAY };

typedef struct {
  const int16_t *data;
  uint32_t       len;
  uint32_t       pos;
  uint32_t       delay;     /* frames to wait before starting, sub-block */
  int32_t        gain;      /* 0..256 */
  uint8_t        pad;       /* for choking, or NO_PAD */
  uint8_t        active;
} Voice_t;

/* A kit is a set of synthesis parameters. Decay figures are "per second" and
   become per-sample multipliers via dcoef(). fmr/fmi are an FM ratio and
   index: a zero index means no FM, which is how the acoustic kits stay
   clean. drive is a soft saturation, exactly identity at zero. */
typedef struct {
  const char *name;
  float k_f0, k_sweep, k_pdec, k_adec, k_click, k_fmr, k_fmi;
  float s_t1, s_t2, s_ndec, s_tdec, s_nmix;
  float h_hp, h_cdec, h_odec, h_lvl;
  float t_f0, t_f1, t_f2, t_adec, t_bend, t_fmr, t_fmi;
  float c_dec, c_hp, r_dec, r_p1, r_p2;
  float drive, level;
} Kit_t;

/* Private variables ---------------------------------------------------------*/
extern void (*AudioOutHook)(uint32_t half);
extern void (*AudioInHalfHook)(void);
extern void (*AudioInFullHook)(void);
extern __IO uint32_t JoyPinPressed;

ALIGN_32BYTES(static int16_t audio_buf[DRUM_FRAMES * 2U]);
static int16_t          sample_pool[POOL_FRAMES];
static uint32_t         pool_used;
static volatile Voice_t voices[DRUM_VOICES];
static volatile uint8_t engine_mute = 1U;
static uint32_t         master_vol  = 70U;
static uint32_t         kit_index;

/* Metronome */
static volatile uint8_t  click_on      = 0U;
static volatile uint8_t  click_restart = 0U;
static volatile uint8_t  click_auto    = 0U;   /* on only for a loop or lesson */
static volatile uint32_t click_bpm     = 100U;
static volatile uint32_t click_beats   = 4U;
static volatile uint32_t click_vol     = 70U;  /* 0..100, 70 = unity */
static uint32_t          click_type;           /* 0 click, 1 wood, 2 bell, 3 beep */
static uint32_t          click_next;      /* ISR only */
static volatile uint32_t click_beat;      /* written by the ISR */
static int16_t          *click_hi;
static int16_t          *click_lo;

/* Looper. The transport advances with the audio clock inside the mixer
   interrupt, so it cannot drift against the metronome - both are derived
   from the same truncated click period. */
static LoopEvt_t         loop_evt[LOOP_MAX_EVT];
static volatile uint16_t loop_n;
static volatile uint32_t loop_pos, loop_len;
static volatile uint8_t  loop_state = LOOP_OFF;
static volatile uint8_t  loop_bars  = 2U;

/* Line in on CN10, the blue jack. The input DMA and the output DMA share the
   SAI clock but not their phase, so completed input halves go through a small
   ring rather than being read straight out of the DMA buffer. */
ALIGN_32BYTES(static int16_t in_buf[DRUM_FRAMES * 2U]);
static int16_t          in_ring[IN_RING_BLOCKS][DRUM_BLOCK * 2U];
static volatile uint8_t in_wr, in_rd;
static volatile uint8_t in_present;
static volatile uint8_t music_level;

/* MIDI in */
static UART_HandleTypeDef huart8;
static int8_t             note_snd[128];   /* note -> sample  */
static int8_t             note_pad[128];   /* note -> grid pad to flash */
static volatile uint8_t   midi_last_note, midi_last_vel;
static volatile uint32_t  midi_count, midi_bytes, midi_rejected;
static volatile char      trig_src = '-';

/* Touch filtering */
static uint8_t   tc_down, tc_miss = TOUCH_RELEASE_POLLS, tc_pend;
static uint32_t  tc_px, tc_py, tc_down_since;
static uint32_t  tc_cx, tc_cy;              /* where a held finger is now */
static int32_t   pwr_since;                 /* when the power key went down */
static int32_t   ui_drag = -1;              /* slider being dragged, or -1 */
static uint32_t  touch_ok, touch_rej, touch_stuck, touch_dup;
static uint32_t  touch_lx, touch_ly;        /* where the last press landed */
static TS_Init_t ts_cfg;                    /* kept so we can re-init */

static const float sin_lut[SIN_LUT_SIZE] = {
  +0.00000000f, +0.02454123f, +0.04906767f, +0.07356456f, +0.09801714f, +0.12241068f,
  +0.14673047f, +0.17096189f, +0.19509032f, +0.21910124f, +0.24298018f, +0.26671276f,
  +0.29028468f, +0.31368174f, +0.33688985f, +0.35989504f, +0.38268343f, +0.40524131f,
  +0.42755509f, +0.44961133f, +0.47139674f, +0.49289819f, +0.51410274f, +0.53499762f,
  +0.55557023f, +0.57580819f, +0.59569930f, +0.61523159f, +0.63439328f, +0.65317284f,
  +0.67155895f, +0.68954054f, +0.70710678f, +0.72424708f, +0.74095113f, +0.75720885f,
  +0.77301045f, +0.78834643f, +0.80320753f, +0.81758481f, +0.83146961f, +0.84485357f,
  +0.85772861f, +0.87008699f, +0.88192126f, +0.89322430f, +0.90398929f, +0.91420976f,
  +0.92387953f, +0.93299280f, +0.94154407f, +0.94952818f, +0.95694034f, +0.96377607f,
  +0.97003125f, +0.97570213f, +0.98078528f, +0.98527764f, +0.98917651f, +0.99247953f,
  +0.99518473f, +0.99729046f, +0.99879546f, +0.99969882f, +1.00000000f, +0.99969882f,
  +0.99879546f, +0.99729046f, +0.99518473f, +0.99247953f, +0.98917651f, +0.98527764f,
  +0.98078528f, +0.97570213f, +0.97003125f, +0.96377607f, +0.95694034f, +0.94952818f,
  +0.94154407f, +0.93299280f, +0.92387953f, +0.91420976f, +0.90398929f, +0.89322430f,
  +0.88192126f, +0.87008699f, +0.85772861f, +0.84485357f, +0.83146961f, +0.81758481f,
  +0.80320753f, +0.78834643f, +0.77301045f, +0.75720885f, +0.74095113f, +0.72424708f,
  +0.70710678f, +0.68954054f, +0.67155895f, +0.65317284f, +0.63439328f, +0.61523159f,
  +0.59569930f, +0.57580819f, +0.55557023f, +0.53499762f, +0.51410274f, +0.49289819f,
  +0.47139674f, +0.44961133f, +0.42755509f, +0.40524131f, +0.38268343f, +0.35989504f,
  +0.33688985f, +0.31368174f, +0.29028468f, +0.26671276f, +0.24298018f, +0.21910124f,
  +0.19509032f, +0.17096189f, +0.14673047f, +0.12241068f, +0.09801714f, +0.07356456f,
  +0.04906767f, +0.02454123f, +0.00000000f, -0.02454123f, -0.04906767f, -0.07356456f,
  -0.09801714f, -0.12241068f, -0.14673047f, -0.17096189f, -0.19509032f, -0.21910124f,
  -0.24298018f, -0.26671276f, -0.29028468f, -0.31368174f, -0.33688985f, -0.35989504f,
  -0.38268343f, -0.40524131f, -0.42755509f, -0.44961133f, -0.47139674f, -0.49289819f,
  -0.51410274f, -0.53499762f, -0.55557023f, -0.57580819f, -0.59569930f, -0.61523159f,
  -0.63439328f, -0.65317284f, -0.67155895f, -0.68954054f, -0.70710678f, -0.72424708f,
  -0.74095113f, -0.75720885f, -0.77301045f, -0.78834643f, -0.80320753f, -0.81758481f,
  -0.83146961f, -0.84485357f, -0.85772861f, -0.87008699f, -0.88192126f, -0.89322430f,
  -0.90398929f, -0.91420976f, -0.92387953f, -0.93299280f, -0.94154407f, -0.94952818f,
  -0.95694034f, -0.96377607f, -0.97003125f, -0.97570213f, -0.98078528f, -0.98527764f,
  -0.98917651f, -0.99247953f, -0.99518473f, -0.99729046f, -0.99879546f, -0.99969882f,
  -1.00000000f, -0.99969882f, -0.99879546f, -0.99729046f, -0.99518473f, -0.99247953f,
  -0.98917651f, -0.98527764f, -0.98078528f, -0.97570213f, -0.97003125f, -0.96377607f,
  -0.95694034f, -0.94952818f, -0.94154407f, -0.93299280f, -0.92387953f, -0.91420976f,
  -0.90398929f, -0.89322430f, -0.88192126f, -0.87008699f, -0.85772861f, -0.84485357f,
  -0.83146961f, -0.81758481f, -0.80320753f, -0.78834643f, -0.77301045f, -0.75720885f,
  -0.74095113f, -0.72424708f, -0.70710678f, -0.68954054f, -0.67155895f, -0.65317284f,
  -0.63439328f, -0.61523159f, -0.59569930f, -0.57580819f, -0.55557023f, -0.53499762f,
  -0.51410274f, -0.49289819f, -0.47139674f, -0.44961133f, -0.42755509f, -0.40524131f,
  -0.38268343f, -0.35989504f, -0.33688985f, -0.31368174f, -0.29028468f, -0.26671276f,
  -0.24298018f, -0.21910124f, -0.19509032f, -0.17096189f, -0.14673047f, -0.12241068f,
  -0.09801714f, -0.07356456f, -0.04906767f, -0.02454123f,
};

/* velocity 0..127 -> linear gain 0..256, amplitude ~ vel^1.3 */
static const uint16_t vel_gain[128] = {
     0,    0,    1,    2,    3,    4,    5,    6,    7,    8,    9,   11,
    12,   13,   15,   16,   17,   19,   20,   22,   23,   25,   26,   28,
    29,   31,   33,   34,   36,   38,   39,   41,   43,   44,   46,   48,
    50,   52,   53,   55,   57,   59,   61,   63,   65,   66,   68,   70,
    72,   74,   76,   78,   80,   82,   84,   86,   88,   90,   92,   94,
    97,   99,  101,  103,  105,  107,  109,  111,  114,  116,  118,  120,
   122,  125,  127,  129,  131,  134,  136,  138,  140,  143,  145,  147,
   150,  152,  154,  157,  159,  161,  164,  166,  168,  171,  173,  176,
   178,  180,  183,  185,  188,  190,  193,  195,  197,  200,  202,  205,
   207,  210,  212,  215,  217,  220,  222,  225,  228,  230,  233,  235,
   238,  240,  243,  246,  248,  251,  253,  256,
};

#define NUM_KITS 14U

static const Kit_t kits[NUM_KITS] = {
  { "STANDARD",
    45.0f, 95.0f, 38.0f, 9.0f, 0.5f, 0.0f, 0.0f,
    185.0f, 331.0f, 19.0f, 26.0f, 0.75f,
    0.8f, 95.0f, 13.0f, 16000.0f,
    220.0f, 160.0f, 110.0f, 7.5f, 0.35f, 0.0f, 0.0f,
    3.9f, 0.72f, 2.6f, 523.0f, 787.0f,
    0.0f, 1.0f,
  },
  { "ROOM",
    45.0f, 95.0f, 38.0f, 7.0f, 0.5f, 0.0f, 0.0f,
    185.0f, 331.0f, 15.0f, 21.0f, 0.75f,
    0.8f, 95.0f, 10.0f, 16000.0f,
    220.0f, 160.0f, 110.0f, 6.0f, 0.35f, 0.0f, 0.0f,
    2.9f, 0.72f, 2.1f, 523.0f, 787.0f,
    0.0f, 1.05f,
  },
  { "POWER",
    42.0f, 110.0f, 30.0f, 6.5f, 0.5f, 0.0f, 0.0f,
    185.0f, 331.0f, 13.0f, 26.0f, 0.8f,
    0.8f, 95.0f, 13.0f, 16000.0f,
    200.0f, 145.0f, 100.0f, 5.6f, 0.35f, 0.0f, 0.0f,
    2.6f, 0.72f, 2.0f, 523.0f, 787.0f,
    0.15f, 1.12f,
  },
  { "JAZZ",
    55.0f, 80.0f, 38.0f, 13.0f, 0.5f, 0.0f, 0.0f,
    210.0f, 360.0f, 26.0f, 26.0f, 0.8f,
    0.8f, 120.0f, 16.0f, 13000.0f,
    250.0f, 185.0f, 135.0f, 10.0f, 0.35f, 0.0f, 0.0f,
    4.4f, 0.72f, 3.0f, 523.0f, 787.0f,
    0.0f, 0.85f,
  },
  { "BRUSH",
    52.0f, 70.0f, 38.0f, 14.0f, 0.2f, 0.0f, 0.0f,
    185.0f, 331.0f, 12.0f, 40.0f, 0.95f,
    0.8f, 80.0f, 13.0f, 10000.0f,
    220.0f, 160.0f, 110.0f, 11.0f, 0.35f, 0.0f, 0.0f,
    3.9f, 0.72f, 2.6f, 523.0f, 787.0f,
    0.0f, 0.75f,
  },
  { "VINTAGE",
    45.0f, 95.0f, 38.0f, 10.0f, 0.35f, 0.0f, 0.0f,
    185.0f, 331.0f, 17.0f, 26.0f, 0.75f,
    0.62f, 95.0f, 13.0f, 14000.0f,
    220.0f, 160.0f, 110.0f, 7.5f, 0.35f, 0.0f, 0.0f,
    3.9f, 0.6f, 2.6f, 523.0f, 787.0f,
    0.25f, 0.95f,
  },
  { "ELECTRO",
    50.0f, 85.0f, 46.0f, 11.0f, 0.15f, 0.0f, 0.0f,
    220.0f, 440.0f, 26.0f, 30.0f, 0.45f,
    0.88f, 130.0f, 17.0f, 16000.0f,
    240.0f, 180.0f, 130.0f, 9.0f, 0.6f, 0.0f, 0.0f,
    4.5f, 0.8f, 3.4f, 523.0f, 787.0f,
    0.0f, 0.95f,
  },
  { "TR-808",
    38.0f, 60.0f, 55.0f, 4.5f, 0.25f, 0.0f, 0.0f,
    185.0f, 331.0f, 24.0f, 34.0f, 0.6f,
    0.9f, 150.0f, 18.0f, 14000.0f,
    190.0f, 140.0f, 95.0f, 5.5f, 0.5f, 0.0f, 0.0f,
    3.2f, 0.82f, 2.4f, 523.0f, 787.0f,
    0.0f, 1.0f,
  },
  { "TR-909",
    46.0f, 120.0f, 60.0f, 8.0f, 0.55f, 0.0f, 0.0f,
    190.0f, 340.0f, 20.0f, 26.0f, 0.85f,
    0.9f, 110.0f, 15.0f, 16500.0f,
    210.0f, 155.0f, 105.0f, 7.0f, 0.35f, 0.0f, 0.0f,
    3.5f, 0.84f, 2.6f, 523.0f, 787.0f,
    0.2f, 1.0f,
  },
  { "LINN 80s",
    48.0f, 95.0f, 38.0f, 10.0f, 0.4f, 0.0f, 0.0f,
    185.0f, 331.0f, 22.0f, 26.0f, 0.7f,
    0.8f, 115.0f, 14.0f, 16000.0f,
    220.0f, 160.0f, 110.0f, 8.5f, 0.35f, 0.0f, 0.0f,
    3.0f, 0.72f, 2.6f, 523.0f, 787.0f,
    0.1f, 1.0f,
  },
  { "FM BELL",
    45.0f, 95.0f, 38.0f, 7.0f, 0.5f, 2.5f, 0.9f,
    300.0f, 520.0f, 19.0f, 26.0f, 0.3f,
    0.9f, 95.0f, 13.0f, 16000.0f,
    220.0f, 160.0f, 110.0f, 6.0f, 0.35f, 3.5f, 1.1f,
    3.9f, 0.72f, 2.2f, 700.0f, 1100.0f,
    0.0f, 0.9f,
  },
  { "INDUSTRY",
    45.0f, 95.0f, 38.0f, 6.0f, 0.8f, 1.5f, 0.45f,
    185.0f, 331.0f, 10.0f, 14.0f, 0.9f,
    0.86f, 70.0f, 8.0f, 16000.0f,
    220.0f, 160.0f, 110.0f, 5.0f, 0.35f, 2.0f, 0.6f,
    2.2f, 0.72f, 1.8f, 523.0f, 787.0f,
    0.75f, 1.0f,
  },
  { "SUB HSE",
    32.0f, 45.0f, 70.0f, 5.5f, 0.6f, 0.0f, 0.0f,
    185.0f, 331.0f, 28.0f, 26.0f, 0.7f,
    0.8f, 160.0f, 20.0f, 16000.0f,
    180.0f, 130.0f, 90.0f, 8.0f, 0.35f, 0.0f, 0.0f,
    3.6f, 0.72f, 2.6f, 523.0f, 787.0f,
    0.0f, 1.05f,
  },
  { "METAL",
    48.0f, 100.0f, 50.0f, 9.0f, 0.9f, 0.0f, 0.0f,
    230.0f, 420.0f, 22.0f, 26.0f, 0.88f,
    0.92f, 105.0f, 12.0f, 17000.0f,
    230.0f, 170.0f, 120.0f, 8.0f, 0.35f, 0.0f, 0.0f,
    3.4f, 0.86f, 2.3f, 523.0f, 787.0f,
    0.35f, 1.05f,
  },
};

#define COL_SHELL 0xFFA01828U      /* wine red lacquer */
#define COL_BRASS 0xFFD8A838U

static Pad_t pads[NUM_PADS] = {
  { "BASS",  0, KICK_LEN,  COL_SHELL, 0, 0, 0, 0, 0, 0 },
  { "SOOLO", 0, SNARE_LEN, COL_SHELL, 0, 0, 0, 0, 0, 0 },
  { "HAT KINNI", 0, HATC_LEN,  COL_BRASS, 0, 0, 0, 0, 0, 0 },
  { "HAT LAHTI", 0, HATO_LEN,  COL_BRASS, 0, 0, 0, 0, 0, 0 },
  { "TOMM 1", 0, TOM1_LEN,  COL_SHELL, 0, 0, 0, 0, 0, 0 },
  { "TOMM 2", 0, TOM2_LEN,  COL_SHELL, 0, 0, 0, 0, 0, 0 },
  { "TOMM 3", 0, TOM3_LEN,  COL_SHELL, 0, 0, 0, 0, 0, 0 },
  { "CRASH", 0, CRASH_LEN, COL_BRASS, 0, 0, 0, 0, 0, 0 },
  { "RIDE",  0, RIDE_LEN,  COL_BRASS, 0, 0, 0, 0, 0, 0 },
  { "STICK", 0, STICK_LEN, UTIL_LCD_COLOR_DARKGRAY,    0, 0, 0, 0, 0, 0 },
  { "RIM",   0, RIMSH_LEN, UTIL_LCD_COLOR_DARKGRAY,    0, 0, 0, 0, 0, 0 },
};

static const uint32_t lcd_levels[4] = { 25U, 50U, 75U, 100U };
static uint8_t        lcd_level = 2U;
static const int32_t  music_gains[4] = { 0, 90, 170, 256 };
static volatile int32_t out_peak;           /* loudest sample since last read */

/* The visible frame buffer is LCD layer 0 at the start of SDRAM. Everything is
   drawn in cv and copied across whole, so nothing flickers; scene holds the
   page background that goes back under anything being redrawn. */
static uint32_t *const cv    = (uint32_t *)0xD0400000U;
static uint32_t *const scene = (uint32_t *)0xD0600000U;

/* Private function prototypes -----------------------------------------------*/
static void    DrumPad_BuildKit(uint32_t k);
static void    DrumPad_Trigger(uint32_t pad, uint8_t vel);
static void    DrumPad_FillHalf(uint32_t half);
static uint8_t touch_press(uint32_t *x, uint32_t *y);
static void    MidiIn_Init(void);
static void    MidiMap_Init(void);

/* ---------------------------------------------------------------------------*/
/* Synthesis                                                                   */
/* ---------------------------------------------------------------------------*/

static uint32_t rng = 0x2545F491U;

static inline float dp_noise(void)
{
  rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
  return (float)(int32_t)rng * (1.0f / 2147483648.0f);
}

static inline float dp_sin(float phase)          /* phase in turns, 0..1 */
{
  float    x  = phase * (float)SIN_LUT_SIZE;
  uint32_t i  = (uint32_t)x;
  float    fr = x - (float)i;
  uint32_t i0 = i & (SIN_LUT_SIZE - 1U);
  uint32_t i1 = (i0 + 1U) & (SIN_LUT_SIZE - 1U);
  return sin_lut[i0] + (sin_lut[i1] - sin_lut[i0]) * fr;
}

/* Same, but tolerates a phase pushed outside 0..1 by FM. */
static inline float dp_sin_ph(float p)
{
  p -= (float)(int32_t)p;
  if (p < 0.0f) p += 1.0f;
  return dp_sin(p);
}

/* Cubic soft clip. Exactly identity at drive 0, so the acoustic kits are
   untouched; the result is scaled back so drive changes character rather
   than loudness. */
static inline float shape(float x, float drive)
{
  if (drive <= 0.0f) return x;
  float y = x * (1.0f + drive * 4.0f);
  if      (y >  1.0f) y =  1.0f;
  else if (y < -1.0f) y = -1.0f;
  else                y = 1.5f * y - 0.5f * y * y * y;
  return y / (1.0f + drive * 1.5f);
}

static inline int16_t clip16f(float v)
{
  if (v >  32767.0f) return  32767;
  if (v < -32768.0f) return -32768;
  return (int16_t)v;
}

static inline float step_phase(float ph, float freq)
{
  ph += freq * (1.0f / (float)DRUM_SR);
  if (ph >= 1.0f) ph -= 1.0f;
  return ph;
}

/* decay rate in "per second" -> per-sample multiplier */
static inline float dcoef(float rate) { return expf(-rate / (float)DRUM_SR); }

static int16_t *pool_take(uint32_t n)
{
  int16_t *p = &sample_pool[pool_used];
  pool_used += n;
  return p;
}

static void gen_kick(int16_t *d, uint32_t n, const Kit_t *k)
{
  float ph = 0.f, mph = 0.f, amp = 1.f, pit = 1.f, clk = 1.f;
  float ca = dcoef(k->k_adec), cp = dcoef(k->k_pdec), cc = dcoef(320.f);
  for (uint32_t i = 0; i < n; i++)
  {
    float f = k->k_f0 + k->k_sweep * pit;
    float m = 0.f;
    if (k->k_fmi > 0.f)
    {
      mph = step_phase(mph, f * k->k_fmr);
      m   = dp_sin(mph) * k->k_fmi * pit;     /* index follows the pitch env */
    }
    ph = step_phase(ph, f);
    float s = dp_sin_ph(ph + m) * amp + dp_noise() * clk * k->k_click;
    d[i] = clip16f(shape(s, k->drive) * 26000.f * k->level);
    amp *= ca; pit *= cp; clk *= cc;
  }
}

static void gen_snare(int16_t *d, uint32_t n, const Kit_t *k)
{
  float p1 = 0.f, p2 = 0.f, en = 1.f, et = 1.f;
  float cn = dcoef(k->s_ndec), ct = dcoef(k->s_tdec);
  for (uint32_t i = 0; i < n; i++)
  {
    p1 = step_phase(p1, k->s_t1);
    p2 = step_phase(p2, k->s_t2);
    float tone = (dp_sin(p1) * 0.6f + dp_sin(p2) * 0.4f) * et * 0.5f;
    float s    = dp_noise() * en * k->s_nmix + tone;
    d[i] = clip16f(shape(s, k->drive) * 22000.f * k->level);
    en *= cn; et *= ct;
  }
}

/* Two cascaded one-pole high-pass stages give the noise a metallic edge.
   A low h_hp leaves more low end in, which is what makes VINTAGE dark. */
static void gen_hat(int16_t *d, uint32_t n, const Kit_t *k, float rate)
{
  float h1 = 0.f, h2 = 0.f, xp = 0.f, yp = 0.f, amp = 1.f;
  float ca = dcoef(rate), hp = k->h_hp;
  for (uint32_t i = 0; i < n; i++)
  {
    float x = dp_noise();
    h1 = hp * (h1 + x  - xp); xp = x;
    h2 = hp * (h2 + h1 - yp); yp = h1;
    d[i] = clip16f(shape(h2 * amp, k->drive) * k->h_lvl * k->level);
    amp *= ca;
  }
}

static void gen_tom(int16_t *d, uint32_t n, const Kit_t *k, float f0)
{
  float ph = 0.f, mph = 0.f, amp = 1.f, pit = 1.f, clk = 1.f;
  float ca = dcoef(k->t_adec), cp = dcoef(22.f), cc = dcoef(180.f);
  for (uint32_t i = 0; i < n; i++)
  {
    float f = f0 * (1.f + k->t_bend * pit);
    float m = 0.f;
    if (k->t_fmi > 0.f)
    {
      mph = step_phase(mph, f * k->t_fmr);
      m   = dp_sin(mph) * k->t_fmi * amp;
    }
    ph = step_phase(ph, f);
    float s = dp_sin_ph(ph + m) * amp + dp_noise() * clk * 0.25f;
    d[i] = clip16f(shape(s, k->drive) * 23000.f * k->level);
    amp *= ca; pit *= cp; clk *= cc;
  }
}

static void gen_crash(int16_t *d, uint32_t n, const Kit_t *k)
{
  float h1 = 0.f, h2 = 0.f, xp = 0.f, yp = 0.f, amp = 1.f, att = 1.f;
  float ca = dcoef(k->c_dec), cat = dcoef(260.f), hp = k->c_hp;
  for (uint32_t i = 0; i < n; i++)
  {
    float x = dp_noise();
    h1 = hp * (h1 + x  - xp); xp = x;
    h2 = hp * (h2 + h1 - yp); yp = h1;
    d[i] = clip16f(shape(h2 * amp * (1.f - att), k->drive) * 20000.f * k->level);
    amp *= ca; att *= cat;
  }
}

/* Ride: less wash than the crash, plus a tonal ping that decays faster,
   which is what makes it read as a ride and not a splash. */
static void gen_ride(int16_t *d, uint32_t n, const Kit_t *k)
{
  float h1 = 0.f, xp = 0.f, p1 = 0.f, p2 = 0.f;
  float amp = 1.f, ping = 1.f, att = 1.f;
  float ca = dcoef(k->r_dec), cpg = dcoef(9.f), cat = dcoef(900.f);
  for (uint32_t i = 0; i < n; i++)
  {
    float x = dp_noise();
    h1 = 0.70f * (h1 + x - xp); xp = x;
    p1 = step_phase(p1, k->r_p1);
    p2 = step_phase(p2, k->r_p2);
    float tone = (dp_sin(p1) * 0.6f + dp_sin(p2) * 0.4f) * ping;
    float s    = (h1 * amp * 0.55f + tone * 0.45f) * (1.f - att);
    d[i] = clip16f(shape(s, k->drive) * 21000.f * k->level);
    amp *= ca; ping *= cpg; att *= cat;
  }
}

/* Cross-stick: stick on the rim with the tip on the head. Woody, almost no
   body, gone in under a tenth of a second. */
static void gen_stick(int16_t *d, uint32_t n, const Kit_t *k)
{
  float p1 = 0.f, p2 = 0.f, amp = 1.f, tr = 1.f;
  float ca = dcoef(55.f), ct = dcoef(400.f);
  for (uint32_t i = 0; i < n; i++)
  {
    p1 = step_phase(p1, 560.f);
    p2 = step_phase(p2, 1270.f);
    float sg = (dp_sin(p1) * 0.5f + dp_sin(p2) * 0.5f) * amp + dp_noise() * tr * 0.6f;
    d[i] = clip16f(shape(sg, k->drive) * 20000.f * k->level);
    amp *= ca; tr *= ct;
  }
}

/* Tom rimshot: bright metallic crack over a short tonal body. One sample
   serves all three toms - a rimshot is mostly stick-on-metal, and the drum
   under it barely speaks. */
static void gen_rim(int16_t *d, uint32_t n, const Kit_t *k)
{
  float h1 = 0.f, xp = 0.f, p1 = 0.f, amp = 1.f, body = 1.f;
  float ca = dcoef(30.f), cb = dcoef(14.f);
  for (uint32_t i = 0; i < n; i++)
  {
    float x = dp_noise();
    h1 = 0.86f * (h1 + x - xp); xp = x;
    p1 = step_phase(p1, 420.f);
    float sg = h1 * amp * 0.7f + dp_sin(p1) * body * 0.4f;
    d[i] = clip16f(shape(sg, k->drive) * 21000.f * k->level);
    amp *= ca; body *= cb;
  }
}

static void gen_click(int16_t *d, uint32_t n, uint32_t type, uint32_t accent)
{
  static const float freq[4][2] = {
    { 1150.f, 1600.f }, { 800.f, 1080.f }, { 560.f, 750.f }, { 1000.f, 2000.f },
  };
  float f  = freq[type][accent];
  float p1 = 0.f, p2 = 0.f, amp = 1.f, tr = 1.f;
  float ca = dcoef((type == 1U) ? 110.f : (type == 2U) ? 55.f : 90.f);
  float ct = dcoef((type == 1U) ? 260.f : 600.f);
  for (uint32_t i = 0; i < n; i++)
  {
    float sg;
    p1 = step_phase(p1, f);
    p2 = step_phase(p2, f * ((type == 1U) ? 2.42f : 1.504f));
    if      (type == 0U) sg = dp_sin(p1) * amp + dp_noise() * tr * 0.4f;
    else if (type == 1U) sg = dp_sin(p1) * amp * 0.9f + dp_sin(p2) * tr * 0.3f;
    else if (type == 2U) sg = (((p1 < 0.5f) ? 0.4f : -0.4f) + ((p2 < 0.5f) ? 0.4f : -0.4f)) * amp;
    else                 sg = (i < 1440U) ? dp_sin(p1) * 0.5f : 0.f;
    if (type == 3U && i < 96U)    sg *= (float)i / 96.f;           /* no edges on the beep */
    if (type == 3U && i > 1296U && i < 1440U) sg *= (float)(1440U - i) / 144.f;
    if (n - i < 240U) sg *= (float)(n - i) / 240.f;
    d[i] = clip16f(sg * 20000.f);
    amp *= ca; tr *= ct;
  }
}

/* Re-synthesises every sample. Mutes the engine and drops all voices first,
   because the mixer interrupt reads the very buffers being rewritten. */
static void DrumPad_BuildKit(uint32_t ki)
{
  const Kit_t *k = &kits[ki];

  engine_mute = 1U;
  uint32_t pm = __get_PRIMASK();
  __disable_irq();
  for (uint32_t i = 0; i < DRUM_VOICES; i++) voices[i].active = 0U;
  __set_PRIMASK(pm);

  pool_used = 0U;
  for (uint32_t i = 0; i < NUM_PADS; i++) pads[i].data = pool_take(pads[i].len);
  click_hi = pool_take(CLICKHI_LEN);
  click_lo = pool_take(CLICKLO_LEN);

  rng = 0x2545F491U;                     /* same noise every time, repeatable */
  gen_kick (pads[PAD_KICK ].data, KICK_LEN,  k);
  gen_snare(pads[PAD_SNARE].data, SNARE_LEN, k);
  gen_hat  (pads[PAD_HATC ].data, HATC_LEN,  k, k->h_cdec);
  gen_hat  (pads[PAD_HATO ].data, HATO_LEN,  k, k->h_odec);
  gen_tom  (pads[PAD_TOM1 ].data, TOM1_LEN,  k, k->t_f0);
  gen_tom  (pads[PAD_TOM2 ].data, TOM2_LEN,  k, k->t_f1);
  gen_tom  (pads[PAD_TOM3 ].data, TOM3_LEN,  k, k->t_f2);
  gen_crash(pads[PAD_CRASH].data, CRASH_LEN, k);
  gen_ride (pads[PAD_RIDE ].data, RIDE_LEN,  k);
  gen_stick(pads[PAD_STICK].data, STICK_LEN, k);
  gen_rim  (pads[PAD_RIMSH].data, RIMSH_LEN, k);
  gen_click(click_hi, CLICKHI_LEN, click_type, 1U);
  gen_click(click_lo, CLICKLO_LEN, click_type, 0U);

  engine_mute = 0U;
}

/* ---------------------------------------------------------------------------*/
/* Voice allocation and mixing                                                 */
/* ---------------------------------------------------------------------------*/

/* Safe from thread or interrupt context: saves and restores PRIMASK rather
   than unconditionally re-enabling interrupts. */
static void voice_start(const int16_t *data, uint32_t len, int32_t gain,
                        uint32_t delay, uint8_t pad)
{
  uint32_t pick = 0U, best = 0U;
  int32_t  freei = -1;

  for (uint32_t i = 0; i < DRUM_VOICES; i++)
  {
    if (!voices[i].active) { freei = (int32_t)i; break; }
    uint32_t prog = (voices[i].pos << 8) / (voices[i].len ? voices[i].len : 1U);
    if (prog >= best) { best = prog; pick = i; }
  }
  if (freei >= 0) pick = (uint32_t)freei;

  uint32_t pm = __get_PRIMASK();
  __disable_irq();
  voices[pick].data   = data;
  voices[pick].len    = len;
  voices[pick].pos    = 0U;
  voices[pick].delay  = delay;
  voices[pick].gain   = gain;
  voices[pick].pad    = pad;
  voices[pick].active = 1U;
  __set_PRIMASK(pm);
}

static void pad_flash(uint32_t pad, uint8_t vel)
{
  pads[pad].hit_at  = HAL_GetTick();
  pads[pad].hit_vel = vel;
}

/* Mix buffers, used only by the mixer interrupt. */
static int32_t accL[DRUM_BLOCK];
static int32_t accR[DRUM_BLOCK];

/* ---------------------------------------------------------------------------*/
/* Lessons: drum patterns with a small synthesised backing band                */
/* ---------------------------------------------------------------------------*/

#pragma GCC push_options
#pragma GCC optimize ("O2")

/* One bar per string, 'x' = play. Lanes are in pad order. The backing goes
   round four bars, one root note (MIDI) and one M/m chord quality for each. */
typedef struct {
  const char *name;
  int32_t     bpm, steps;
  const char *lane[NUM_GRID];
  const char *bass, *chord, *qual;
  int32_t     root[4];
} Groove_t;

#define NUM_GRV 10

static const Groove_t grooves[NUM_GRV] = {
/* lanes: KICK, SNARE, HAT C, HAT O, TOM 1, TOM 2, TOM 3, CRASH, RIDE; then bass, chords */
  { "ALGUS", 70, 16,
    { "x.......x.......", "....x.......x...", "x...x...x...x...", "", "", "", "", "", "" },
    "x...x...x...x...", "x...............", "MMmM", { 48, 43, 45, 41 } },
  { "ROKK", 90, 16,
    { "x.......x.......", "....x.......x...", "x.x.x.x.x.x.x.x.", "", "", "", "", "", "" },
    "x.x.x.x.x.x.x.x.", "x.......x.......", "MMMM", { 45, 45, 50, 52 } },
  { "ROKK 2", 100, 16,
    { "x.....x.x.......", "....x.......x...", "x.x.x.x.x.x.x.x.", "", "", "", "", "", "" },
    "x.x.x.x.x.x.x.x.", "x.....x.x.......", "mMMM", { 40, 43, 45, 43 } },
  { "POP", 104, 16,
    { "x.....x...x.....", "....x.......x...", "x.x.x.x.x.x.x.x.", "", "", "", "", "", "" },
    "x.....x.x.....x.", "x...x...x...x...", "MMmM", { 41, 43, 45, 48 } },
  { "DISKO", 115, 16,
    { "x...x...x...x...", "....x.......x...", "x...x...x...x...", "..x...x...x...x.", "", "", "", "", "" },
    "x.x.x.x.x.x.x.x.", "..x...x...x...x.", "mmMM", { 45, 50, 43, 48 } },
  { "HIP HOP", 88, 16,
    { "x......x..x.....", "....x.......x...", "x.x.x.x.x.x.x.x.", "", "", "", "", "", "" },
    "x......x..x.....", "x.......x.......", "mmMM", { 41, 41, 49, 51 } },
  { "FUNK", 95, 16,
    { "x.x.......x..x..", "....x..x.x..x..x", "x.x.x.x.x.x.x.x.", "", "", "", "", "", "" },
    "x..x..x...x..x..", "....x..x....x...", "mmMm", { 40, 40, 45, 40 } },
  { "SHUFFLE", 96, 12,
    { "x.....x.....", "...x.....x..", "x.xx.xx.xx.x", "", "", "", "", "", "" },
    "x..x..x..x..", "..x..x..x..x", "MMMM", { 45, 50, 45, 52 } },
  { "REGGAE", 75, 16,
    { "........x.......", "........x.......", "x.x.x.x.x.x.x.x.", "", "", "", "", "", "" },
    "x.....x.x...x...", "....x.......x...", "mmmM", { 45, 45, 50, 43 } },
  { "TOMMID", 80, 16,
    { "x...x...x...x...", "x.x.............", "", "", "....x.x.........", "........x.x.....", "............x.x.", "", "" },
    "x...x...x...x...", "x.......x.......", "MmMM", { 48, 45, 41, 43 } },
};

/* ---- trainer: begin ---- */

enum { GRV_OFF = 0, GRV_DEMO, GRV_PLAY };
enum { J_NONE = 0, J_PERFECT, J_EARLY, J_LATE, J_MISS, J_EXTRA };

#define HIT_WINDOW   5280    /* 110 ms either side counts as that note */
#define HIT_PERFECT  2160    /* 45 ms */
#define TOUCH_LAG    960     /* about what the panel and its filter take */
#define CUE_MS       450     /* how early a drum starts to fill up */

static volatile int32_t grv_state;
static volatile int32_t grv_sel;
static volatile int32_t grv_t;          /* samples since bar 1; negative = count-in */
static volatile int32_t grv_n;          /* next step to sound */
static volatile int32_t grv_f;          /* next step to close for scoring */
static volatile int32_t band_on = 1;
static volatile int32_t grv_got[32];    /* lanes already hit, per open step */
static volatile int32_t sc_perfect, sc_good, sc_miss, sc_extra;
static volatile int32_t judge;
static volatile int32_t judge_tick;

static float bass_ph, bass_inc, bass_env, bass_lvl;
static float chord_env, chord_lvl;
static float chord_ph[3];
static float chord_inc[3];

static int32_t step_on(const char *s, int32_t i)
{
  return ((int32_t)strlen(s) > i && s[i] == 'x') ? 1 : 0;
}

/* From the same truncated beat the metronome uses, so the two stay together. */
static int32_t grv_bar(void)
{
  return (int32_t)((DRUM_SR * 60U) / click_bpm) * 4;
}

static int32_t grv_time(int32_t n)
{
  int32_t steps = grooves[grv_sel].steps, bar = grv_bar();
  return (n / steps) * bar + ((n % steps) * bar) / steps;
}

static float note_inc(int32_t note)
{
  return 440.0f * powf(2.0f, (float)(note - 69) / 12.0f) / 48000.0f;
}

/* Adds samples from..to-1 of the backing band to the mix. */
static void band_render(int32_t from, int32_t to)
{
  if (bass_env < 0.0005f && bass_lvl < 0.0005f && chord_env < 0.0005f && chord_lvl < 0.0005f) return;
  for (int32_t i = from; i < to; i++)
  {
    bass_env  *= 0.99994f;
    chord_env *= 0.99995f;
    bass_lvl  += (bass_env - bass_lvl) * 0.010f;   /* rounds the attack, no clicks */
    chord_lvl += (chord_env - chord_lvl) * 0.006f;
    float b = dp_sin(bass_ph) + 0.40f * dp_sin_ph(bass_ph * 2.0f) + 0.15f * dp_sin_ph(bass_ph * 3.0f);
    float c = 0.0f;
    bass_ph += bass_inc;
    if (bass_ph >= 1.0f) bass_ph -= 1.0f;
    for (int32_t k = 0; k < 3; k++)
    {
      c += dp_sin(chord_ph[k]) + 0.25f * dp_sin_ph(chord_ph[k] * 2.0f);
      chord_ph[k] += chord_inc[k];
      if (chord_ph[k] >= 1.0f) chord_ph[k] -= 1.0f;
    }
    int32_t v = (int32_t)(b * bass_lvl * 5200.0f + c * chord_lvl * 1500.0f);
    accL[i] += v;
    accR[i] += v;
  }
}

/* Sound step n, d samples into this block. */
static void grv_step(int32_t n, int32_t d)
{
  const Groove_t *g = &grooves[grv_sel];
  int32_t s = n % g->steps, bar = (n / g->steps) % 4;

  if (grv_state == GRV_DEMO)
    for (int32_t k = 0; k < (int32_t)NUM_GRID; k++)
      if (step_on(g->lane[k], s) != 0)
      {
        int32_t vel = (k == PAD_HATC && (s % 4) != 0) ? 70 : 100;
        voice_start(pads[k].data, pads[k].len, (int32_t)vel_gain[vel], (uint32_t)d, (uint8_t)k);
        pad_flash((uint32_t)k, (uint8_t)vel);
      }

  if (band_on == 0) return;
  if (step_on(g->bass, s) != 0) { bass_inc = note_inc(g->root[bar]); bass_env = 1.0f; }
  if (step_on(g->chord, s) != 0)
  {
    int32_t r = g->root[bar] + 12;
    chord_inc[0] = note_inc(r);
    chord_inc[1] = note_inc(r + ((g->qual[bar] == 'm') ? 3 : 4));
    chord_inc[2] = note_inc(r + 7);
    chord_env = 1.0f;
  }
}

/* Called by the mixer for every block. */
static void grv_block(void)
{
  int32_t done = 0;

  if (grv_state != GRV_OFF)
  {
    while (grv_time(grv_n) < grv_t + (int32_t)DRUM_BLOCK)
    {
      int32_t d = grv_time(grv_n) - grv_t;
      if (d < 0) d = 0;
      if (d > done) { band_render(done, d); done = d; }
      grv_step(grv_n, d);
      grv_n = grv_n + 1;
    }
  }
  band_render(done, (int32_t)DRUM_BLOCK);
  if (grv_state == GRV_OFF) return;

  uint32_t pm = __get_PRIMASK();
  __disable_irq();                         /* MIDI hits preempt the mixer */
  while (grv_time(grv_f) + HIT_WINDOW < grv_t)
  {
    const Groove_t *g = &grooves[grv_sel];
    if (grv_state == GRV_PLAY)
      for (int32_t k = 0; k < (int32_t)NUM_GRID; k++)
        if (step_on(g->lane[k], grv_f % g->steps) != 0 && (grv_got[grv_f % 32] & (1 << k)) == 0)
        {
          sc_miss = sc_miss + 1; judge = J_MISS; judge_tick = (int32_t)HAL_GetTick();
        }
    grv_got[grv_f % 32] = 0;
    grv_f = grv_f + 1;
  }
  grv_t = grv_t + (int32_t)DRUM_BLOCK;
  __set_PRIMASK(pm);
}

/* Score a live hit against the nearest note still open on that drum. */
static void grv_judge(int32_t lane, int32_t lag)
{
  if (grv_state != GRV_PLAY) return;

  uint32_t pm = __get_PRIMASK();
  __disable_irq();
  int32_t t = grv_t - lag, best = HIT_WINDOW + 1, at = -1, early = 0;
  for (int32_t n = grv_f; n < grv_f + 32; n++)
  {
    int32_t dt = grv_time(n) - t;
    if (dt > HIT_WINDOW) break;
    if (step_on(grooves[grv_sel].lane[lane], n % grooves[grv_sel].steps) == 0) continue;
    if ((grv_got[n % 32] & (1 << lane)) != 0) continue;
    int32_t a = (dt < 0) ? -dt : dt;
    if (a < best) { best = a; at = n; early = (dt > 0) ? 1 : 0; }
  }
  if (at >= 0)
  {
    grv_got[at % 32] = grv_got[at % 32] | (1 << lane);
    if (best <= HIT_PERFECT) { sc_perfect = sc_perfect + 1; judge = J_PERFECT; }
    else                     { sc_good = sc_good + 1; judge = (early != 0) ? J_EARLY : J_LATE; }
    judge_tick = (int32_t)HAL_GetTick();
  }
  else if (t >= 0) { sc_extra = sc_extra + 1; judge = J_EXTRA; judge_tick = (int32_t)HAL_GetTick(); }
  __set_PRIMASK(pm);
}

/* 0 = nothing coming on this drum, up to 20 = hit it now. */
static int32_t grv_cue(int32_t lane)
{
  if (grv_state == GRV_OFF) return 0;
  int32_t t = grv_t, f = grv_f;
  for (int32_t n = f; n < f + 32; n++)
  {
    int32_t ms = (grv_time(n) - t) / 48;
    if (ms > CUE_MS) return 0;
    if (step_on(grooves[grv_sel].lane[lane], n % grooves[grv_sel].steps) == 0) continue;
    if ((grv_got[n % 32] & (1 << lane)) != 0) continue;
    if (ms < 0) { if (grv_state == GRV_PLAY) return 20; else continue; }
    return 20 - (ms * 19) / CUE_MS;
  }
  return 0;
}

/* Percent; a late or early hit is worth 60, a stray one costs half a note. */
static int32_t grv_score(void)
{
  int32_t n = (sc_perfect + sc_good + sc_miss) * 2 + sc_extra;
  return (n == 0) ? 0 : (sc_perfect * 200 + sc_good * 120) / n;
}

/* ---- trainer: end ---- */

#pragma GCC pop_options

/* A live hit, from touch or MIDI. Looped hits are fired straight from the
   mixer instead, so a loop never records itself. */
/* snd is the sample to play; flash is the grid pad to light, which differs
   for the rim voices - a cross-stick lights the snare, not a
   drum of its own, because it is played on the same drum. */
static void DrumPad_TriggerEx(uint32_t snd, uint32_t flash, uint8_t vel)
{
  if (engine_mute) return;
  if (vel > 127U) vel = 127U;

  grv_judge((int32_t)flash, (trig_src == 'T') ? TOUCH_LAG : 0);

  if (loop_state == LOOP_REC && loop_n < LOOP_MAX_EVT)
  {
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    loop_evt[loop_n].frame = loop_pos;      /* block-start: 2.7 ms grid */
    loop_evt[loop_n].snd   = (uint8_t)snd;
    loop_evt[loop_n].flash = (uint8_t)flash;
    loop_evt[loop_n].vel   = vel;
    loop_n++;
    __set_PRIMASK(pm);
  }

  voice_start(pads[snd].data, pads[snd].len,
              (int32_t)vel_gain[vel], 0U, (uint8_t)snd);
  pad_flash(flash, vel);
}

static void DrumPad_Trigger(uint32_t pad, uint8_t vel)
{
  DrumPad_TriggerEx(pad, pad, vel);
}

/* Loop length is derived from the same truncated click period the metronome
   uses, so bars line up with clicks exactly rather than approximately. */
static uint32_t Loop_Length(void)
{
  uint32_t period = (DRUM_SR * 60U) / click_bpm;
  return period * click_beats * loop_bars;
}

/* Changing tempo rescales what is already recorded instead of discarding it.
   Rounded, because dragging the tempo slider does this many times over. */
static void Loop_Retime(void)
{
  uint32_t nl = Loop_Length();
  uint32_t ol = loop_len;

  uint32_t pm = __get_PRIMASK();
  __disable_irq();
  if (ol && nl && loop_n)
    for (uint32_t i = 0; i < loop_n; i++)
      loop_evt[i].frame = (uint32_t)(((uint64_t)loop_evt[i].frame * nl + ol / 2U) / ol) % nl;
  loop_len = nl;
  if (loop_pos >= nl) loop_pos = 0U;
  __set_PRIMASK(pm);
}

static void Loop_Clear(void)
{
  uint32_t pm = __get_PRIMASK();
  __disable_irq();
  loop_n = 0U; loop_pos = 0U; loop_state = LOOP_OFF;
  __set_PRIMASK(pm);
}

/* Closing the pedal silences a ringing open hat, as a real hi-hat does. */
static void DrumPad_Choke(uint8_t pad)
{
  uint32_t pm = __get_PRIMASK();
  __disable_irq();
  for (uint32_t i = 0; i < DRUM_VOICES; i++)
    if (voices[i].active && voices[i].pad == pad) voices[i].active = 0U;
  __set_PRIMASK(pm);
}

/* Called from the audio-in DMA interrupts. Copies the half the DMA has just
   finished into the ring; drops it if the mixer has fallen behind. */
static void in_capture(uint32_t half)
{
  int16_t *src = &in_buf[half * DRUM_BLOCK * 2U];
  uint8_t  nxt = (uint8_t)((in_wr + 1U) % IN_RING_BLOCKS);

  SCB_InvalidateDCache_by_Addr((uint32_t *)src, DRUM_BLOCK * 2U * 2U);

  if (nxt == in_rd) return;                    /* ring full, drop */
  memcpy(in_ring[in_wr], src, DRUM_BLOCK * 2U * 2U);
  in_wr = nxt;
}

static void in_half(void) { in_capture(0U); }
static void in_full(void) { in_capture(1U); }

/* Runs in the SAI DMA interrupt. half 0 = first half of the buffer. */
static void DrumPad_FillHalf(uint32_t half)
{
  int16_t *out = &audio_buf[half * DRUM_BLOCK * 2U];

  if (engine_mute)
  {
    memset(out, 0, DRUM_BLOCK * 2U * 2U);
    SCB_CleanDCache_by_Addr((uint32_t *)out, DRUM_BLOCK * 2U * 2U);
    return;
  }

  memset(accL, 0, sizeof(accL));
  memset(accR, 0, sizeof(accR));

  /* ---- metronome: schedule any clicks landing inside this block ---- */
  if (click_restart) { click_next = 0U; click_beat = 0U; click_restart = 0U; }
  /* The clock keeps running under a loop or lesson even when it is silent, so
     switching the click back on lands on the beat. */
  if (click_on || loop_state != LOOP_OFF || grv_state != GRV_OFF)
  {
    uint32_t period = (DRUM_SR * 60U) / click_bpm;
    while (click_next < DRUM_BLOCK)
    {
      uint8_t accent = (click_beat == 0U);
      if (click_on)
        voice_start(accent ? click_hi : click_lo,
                  accent ? CLICKHI_LEN : CLICKLO_LEN,
                  ((accent ? 256 : 170) * (int32_t)click_vol) / 70, click_next, NO_PAD);
      click_beat = (click_beat + 1U) % click_beats;
      click_next += period;
    }
    click_next -= DRUM_BLOCK;
  }

  /* ---- looper: fire anything landing inside this block, then advance ---- */
  /* Everything except OFF plays back - including ARM, because you have to
     hear the loop during the pass you are waiting to overdub onto. */
  if (loop_len && loop_state != LOOP_OFF)
  {
    uint32_t s0 = loop_pos;
    for (uint32_t i = 0; i < loop_n; i++)
    {
      uint32_t fr = loop_evt[i].frame;
      uint32_t d  = (fr >= s0) ? (fr - s0) : (fr + loop_len - s0);  /* wraps */
      if (d < DRUM_BLOCK)
      {
        uint8_t sn = loop_evt[i].snd;
        voice_start(pads[sn].data, pads[sn].len,
                    (int32_t)vel_gain[loop_evt[i].vel], d, sn);
        pad_flash(loop_evt[i].flash, loop_evt[i].vel);
      }
    }
  }
  if (loop_len && loop_state != LOOP_OFF)
  {
    loop_pos += DRUM_BLOCK;
    if (loop_pos >= loop_len)
    {
      loop_pos -= loop_len;
      /* arming waits for the top of the loop so the take starts on beat 1 */
      if (loop_state == LOOP_ARM) loop_state = LOOP_REC;
    }
  }

  /* ---- lesson and its backing band ---- */
  grv_block();

  /* ---- drum voices ---- */
  for (uint32_t v = 0; v < DRUM_VOICES; v++)
  {
    if (!voices[v].active) continue;

    uint32_t off = 0U;
    if (voices[v].delay)
    {
      if (voices[v].delay >= DRUM_BLOCK) { voices[v].delay -= DRUM_BLOCK; continue; }
      off = voices[v].delay;
      voices[v].delay = 0U;
    }

    const int16_t *s   = voices[v].data;
    uint32_t       pos = voices[v].pos;
    uint32_t       len = voices[v].len;
    int32_t        g   = voices[v].gain;
    uint32_t       n   = DRUM_BLOCK - off;

    if ((len - pos) < n) n = len - pos;
    for (uint32_t i = 0; i < n; i++)
    {
      int32_t x = ((int32_t)s[pos + i] * g) >> 8;
      accL[off + i] += x;                 /* drums are mono, centred */
      accR[off + i] += x;
    }

    pos += n;
    voices[v].pos = pos;
    if (pos >= len) voices[v].active = 0U;
  }

  /* ---- backing track from the line input, in stereo ---- */
  if (in_rd != in_wr)
  {
    int32_t mg = music_gains[music_level];
    if (mg)
    {
      const int16_t *m = in_ring[in_rd];
      for (uint32_t i = 0; i < DRUM_BLOCK; i++)
      {
        accL[i] += ((int32_t)m[2U * i]      * mg) >> 8;
        accR[i] += ((int32_t)m[2U * i + 1U] * mg) >> 8;
      }
    }
    in_rd = (uint8_t)((in_rd + 1U) % IN_RING_BLOCKS);
  }

  int32_t peak = out_peak;
  for (uint32_t i = 0; i < DRUM_BLOCK; i++)
  {
    int32_t l = accL[i], r = accR[i];
    if (l >  32767) l =  32767;
    if (l < -32768) l = -32768;
    if (r >  32767) r =  32767;
    if (r < -32768) r = -32768;
    if (l > peak) peak = l;
    out[2U * i]      = (int16_t)l;
    out[2U * i + 1U] = (int16_t)r;
  }
  out_peak = peak;

  SCB_CleanDCache_by_Addr((uint32_t *)out, DRUM_BLOCK * 2U * 2U);
}

/* ---------------------------------------------------------------------------*/
/* MIDI input                                                                  */
/* ---------------------------------------------------------------------------*/

/* map(note, sample, pad-to-light) */
static void mm(uint8_t n, int8_t snd, int8_t pad)
{
  note_snd[n] = snd;
  note_pad[n] = pad;
}

static void MidiMap_Init(void)
{
  for (uint32_t i = 0; i < 128U; i++) { note_snd[i] = -1; note_pad[i] = -1; }

  mm(35, PAD_KICK,  PAD_KICK);   mm(36, PAD_KICK,  PAD_KICK);
  mm(38, PAD_SNARE, PAD_SNARE);  mm(40, PAD_SNARE, PAD_SNARE);
  mm(42, PAD_HATC,  PAD_HATC);   mm(44, PAD_HATC,  PAD_HATC);
  mm(46, PAD_HATO,  PAD_HATO);
  mm(48, PAD_TOM1,  PAD_TOM1);
  mm(47, PAD_TOM2,  PAD_TOM2);
  mm(43, PAD_TOM3,  PAD_TOM3);
  mm(49, PAD_CRASH, PAD_CRASH);  mm(52, PAD_CRASH, PAD_CRASH);
  mm(55, PAD_CRASH, PAD_CRASH);  mm(57, PAD_CRASH, PAD_CRASH);
  mm(51, PAD_RIDE,  PAD_RIDE);   mm(53, PAD_RIDE,  PAD_RIDE);
  mm(59, PAD_RIDE,  PAD_RIDE);

  /* Rims. The Mega sends these when a rim switch is closed at strike time;
     they play their own sample but light the head pad they belong to. */
  mm(37, PAD_STICK, PAD_SNARE);  /* snare cross-stick */
  mm(50, PAD_RIMSH, PAD_TOM1);
  mm(45, PAD_RIMSH, PAD_TOM2);
  mm(41, PAD_RIMSH, PAD_TOM3);
}

/* Byte-at-a-time parser, running status aware. */
static void midi_byte(uint8_t b)
{
  static uint8_t status, d1, got, pedal_was;

  if (b >= 0xF8U) return;                 /* realtime, ignore */

  if (b & 0x80U)
  {
    if (b >= 0xF0U) { status = 0U; return; }   /* system common, ignore */
    status = b;
    got    = 0U;
    return;
  }
  if (status == 0U) return;

  if (got == 0U) { d1 = b; got = 1U; return; }
  got = 0U;

  /* Channel filter. The Mega sends GM percussion on channel 10, so the only
     status bytes that can legitimately appear are 0x99 and 0xB9. Anything
     else is noise on an unconnected RX pin, or another device. */
  if (status != 0x99U && status != 0xB9U) { midi_rejected++; return; }

  if (status == 0x99U)                    /* note on */
  {
    if (b > 0U && d1 < 128U)
    {
      int8_t sn = note_snd[d1];
      int8_t fp = note_pad[d1];
      midi_last_note = d1;
      midi_last_vel  = b;
      midi_count++;
      if (sn >= 0) { trig_src = 'M'; DrumPad_TriggerEx((uint32_t)sn, (uint32_t)fp, b); }
    }
  }
  else if (d1 == 4U)                      /* CC4, hi-hat pedal */
  {
    if (b >= 64U && pedal_was < 64U) DrumPad_Choke(PAD_HATO);
    pedal_was = b;
  }
}

void UART8_IRQHandler(void)
{
  uint32_t isr = UART8->ISR;

  if (isr & USART_ISR_ORE) UART8->ICR = USART_ICR_ORECF;
  if (isr & USART_ISR_RXNE_RXFNE)
  {
    midi_bytes++;
    midi_byte((uint8_t)(UART8->RDR & 0xFFU));
  }
}

/*
 * MIDI in on the Arduino header: D0 = PJ9 = UART8_RX.
 *
 * Wiring from the Mega (set MIDI_OVER_USB 0 so it uses Serial1 at 31250):
 *
 *     Mega pin 18 (TX1) ---[ 1k8 ]--+--- D0 on CN6   (PJ9)
 *                                   |
 *                                 [ 3k3 ]
 *                                   |
 *     Mega GND -------------------- +--- GND on CN8
 *
 * The divider is not optional: the Mega drives 5 V and these pins are 3.3 V
 * only. 1k8 / 3k3 gives 3.2 V. Only one direction is wired.
 */
static void MidiIn_Init(void)
{
  GPIO_InitTypeDef g = {0};

  __HAL_RCC_GPIOJ_CLK_ENABLE();
  __HAL_RCC_UART8_CLK_ENABLE();

  g.Pin       = GPIO_PIN_9;                  /* PJ9, ARD D0 */
  g.Mode      = GPIO_MODE_AF_PP;
  g.Pull      = GPIO_PULLUP;                 /* idle high = MIDI idle state */
  g.Speed     = GPIO_SPEED_FREQ_LOW;
  g.Alternate = GPIO_AF8_UART8;
  HAL_GPIO_Init(GPIOJ, &g);

  huart8.Instance                    = UART8;
  huart8.Init.BaudRate               = MIDI_BAUD;
  huart8.Init.WordLength             = UART_WORDLENGTH_8B;
  huart8.Init.StopBits               = UART_STOPBITS_1;
  huart8.Init.Parity                 = UART_PARITY_NONE;
  huart8.Init.Mode                   = UART_MODE_RX;
  huart8.Init.HwFlowCtl              = UART_HWCONTROL_NONE;
  huart8.Init.OverSampling           = UART_OVERSAMPLING_16;
  huart8.Init.OneBitSampling         = UART_ONE_BIT_SAMPLE_DISABLE;
  huart8.Init.ClockPrescaler         = UART_PRESCALER_DIV1;
  huart8.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  (void)HAL_UART_Init(&huart8);

  __HAL_UART_ENABLE_IT(&huart8, UART_IT_RXNE);
  HAL_NVIC_SetPriority(UART8_IRQn, 6, 0);
  HAL_NVIC_EnableIRQ(UART8_IRQn);
}

/* ---------------------------------------------------------------------------*/
/* Touch                                                                       */
/* ---------------------------------------------------------------------------*/

/* The touch panel and the codec share I2C4. If it wedges (attaching a debugger
   to the running board does it) every read costs a second, so restart it. */
extern I2C_HandleTypeDef hbus_i2c4;

static void i2c_recover(void)
{
  __HAL_RCC_I2C4_CLK_ENABLE();
  __HAL_RCC_I2C4_FORCE_RESET();
  __HAL_RCC_I2C4_RELEASE_RESET();
  (void)HAL_I2C_Init(&hbus_i2c4);
}

/*
 * Returns 1 exactly once per confirmed fresh press.
 *
 * Three defences, all earned the hard way:
 *   - a contact must be reported twice, within TOUCH_CONFIRM_PX, before it
 *     counts. A single-poll phantom - ESD, a noise spike on the I2C read, a
 *     stuck coordinate register - never survives this.
 *   - release needs TOUCH_RELEASE_POLLS consecutive not-detected reports, so
 *     one dropped report mid-press does not look like a new press.
 *   - nothing retriggers while the finger stays down. The old "slid onto
 *     another pad" rule was what the panel's coordinate jumps exploited.
 */
static uint8_t touch_press(uint32_t *x, uint32_t *y)
{
  TS_State_t ts = {0};

  if (BSP_TS_GetState(0, &ts) != BSP_ERROR_NONE) { i2c_recover(); return 0U; }

  if (!ts.TouchDetected)
  {
    if (++tc_miss >= TOUCH_RELEASE_POLLS) { tc_miss = TOUCH_RELEASE_POLLS; tc_down = 0U; }
    if (tc_pend) { tc_pend = 0U; touch_rej++; }   /* gone before confirming */
    return 0U;
  }


  tc_miss = 0U;
  if (tc_down)
  {
    /* A slider may be held for as long as it keeps moving. */
    if (ui_drag >= 0 && (ts.TouchX > tc_cx + 3U || tc_cx > ts.TouchX + 3U))
      tc_down_since = HAL_GetTick();
    tc_cx = ts.TouchX; tc_cy = ts.TouchY;

    /* A capacitive panel whose baseline has drifted reports a contact that
       never lifts. Nobody holds a drum pad for a second and a half, so treat
       that as the controller losing its reference and make it re-baseline. */
    if ((HAL_GetTick() - tc_down_since) > TOUCH_STUCK_MS)
    {
      touch_stuck++;
      (void)BSP_TS_DeInit(0);
      (void)BSP_TS_Init(0, &ts_cfg);
      tc_down = 0U; tc_pend = 0U; tc_miss = TOUCH_RELEASE_POLLS;
    }
    return 0U;                                    /* already acted on */
  }

  if (!tc_pend)
  {
    tc_pend = 1U; tc_px = ts.TouchX; tc_py = ts.TouchY;
    return 0U;
  }

  int32_t dx = (int32_t)ts.TouchX - (int32_t)tc_px;
  int32_t dy = (int32_t)ts.TouchY - (int32_t)tc_py;
  if (dx < 0) dx = -dx;
  if (dy < 0) dy = -dy;
  if (dx > (int32_t)TOUCH_CONFIRM_PX || dy > (int32_t)TOUCH_CONFIRM_PX)
  {
    tc_px = ts.TouchX; tc_py = ts.TouchY;         /* jumped: start again */
    touch_rej++;
    return 0U;
  }

  /*
   * Ghost signature, narrow version. The bad read has two properties at
   * once: raw X equals raw Y (after the transform, X + Y == Height-1), and
   * it repeats bit-for-bit because it is a latched register value rather
   * than a finger. Requiring both means an ordinary press that happens to
   * land on that diagonal still gets through, because a real contact always
   * moves by at least a count between polls.
   */
  if (ts.TouchX == tc_px && ts.TouchY == tc_py &&
      (ts.TouchX + ts.TouchY) == (ts_cfg.Height - 1U))
  {
    touch_dup++;
    return 0U;
  }

  tc_pend = 0U; tc_down = 1U; touch_ok++;
  tc_down_since = HAL_GetTick();
  touch_lx = ts.TouchX; touch_ly = ts.TouchY;
  tc_cx = ts.TouchX; tc_cy = ts.TouchY;
  *x = ts.TouchX; *y = ts.TouchY;
  return 1U;
}

/* ---------------------------------------------------------------------------*/
/* UI                                                                          */
/* ---------------------------------------------------------------------------*/

/* Optimised even in the Debug build: this is all per-pixel work. */
#pragma GCC push_options
#pragma GCC optimize ("O2")

static const char *fmt_u(const char *pre, uint32_t v)
{
  static char t[24];
  snprintf(t, sizeof(t), "%s%lu", pre, (unsigned long)v);
  return t;
}

static const char *fmt_diag(int32_t line)
{
  static char t[48];
  if (line == 0)
    snprintf(t, sizeof(t), "MIDI %lu/%lu NOOT %u TUGEVUS %u", (unsigned long)midi_count,
             (unsigned long)midi_bytes, (unsigned)midi_last_note, (unsigned)midi_last_vel);
  else if (line == 1)
    snprintf(t, sizeof(t), "PUUTEID %lu PRAAK %lu", (unsigned long)touch_ok, (unsigned long)touch_rej);
  else
    snprintf(t, sizeof(t), "KORDUS %lu KINNI %lu VIIMANE %c", (unsigned long)touch_dup,
             (unsigned long)touch_stuck, trig_src);
  return t;
}

/* ---- ui drawing: begin ---- */

/* Theme */
#define C_BG0   0xFF0D1017U
#define C_BG1   0xFF1C2230U
#define C_CARD  0xFF1E2431U
#define C_EDGE  0xFF353E50U
#define C_BTN   0xFF363F52U
#define C_WELL  0xFF10141CU
#define C_ACC   0xFFFF9238U
#define C_GRN   0xFF2FA862U
#define C_RED   0xFFD93A44U
#define C_BLU   0xFF3B7BE0U
#define C_TXT   0xFFEEF1F6U
#define C_MUT   0xFF8C96A8U
#define C_WHT   0xFFFFFFFFU
#define C_BLK   0xFF000000U

#define COL_CHROME   0xFFC8CDD4U
#define COL_STEEL    0xFF70767EU
#define COL_HEAD     0xFFF4F0E4U
#define COL_HEAD_RIM 0xFFB9B3A2U
#define COL_HOT      0xFFFFE860U
#define COL_INK      0xFF201810U

/* ---- primitives: anti-aliased, clipped, drawn into the hidden canvas ---- */

static int32_t clip_x0, clip_y0, clip_x1, clip_y1;
static float   sp_l[4];               /* one pixel row as four sub-rows */
static float   sp_r[4];

/* Blend a towards b, t = 0..256. Two channels per multiply. */
static uint32_t col_mix(uint32_t a, uint32_t b, int32_t t)
{
  uint32_t u  = (uint32_t)t, v = 256U - (uint32_t)t;
  uint32_t rb = ((a & 0x00FF00FFU) * v + (b & 0x00FF00FFU) * u) >> 8;
  uint32_t ag = ((a >> 8) & 0x00FF00FFU) * v + ((b >> 8) & 0x00FF00FFU) * u;
  return (rb & 0x00FF00FFU) | (ag & 0xFF00FF00U);
}

static uint32_t col_alpha(uint32_t c, int32_t a)
{
  return (c & 0x00FFFFFFU) | ((uint32_t)a << 24);
}

static void set_clip(int32_t x, int32_t y, int32_t w, int32_t h)
{
  clip_x0 = x; clip_y0 = y; clip_x1 = x + w; clip_y1 = y + h;
}

/* cover = 0..256, on top of the colour's own alpha */
static void px(int32_t x, int32_t y, uint32_t c, int32_t cover)
{
  if (x < clip_x0 || x >= clip_x1 || y < clip_y0 || y >= clip_y1) return;
  int32_t a = (cover * (int32_t)(c >> 24)) / 255;
  if (a <= 0) return;
  c |= 0xFF000000U;
  cv[y * 800 + x] = (a >= 256) ? c : col_mix(cv[y * 800 + x], c, a);
}

static void hspan(int32_t x0, int32_t x1, int32_t y, uint32_t c)
{
  if (y < clip_y0 || y >= clip_y1) return;
  if (x0 < clip_x0) x0 = clip_x0;
  if (x1 > clip_x1) x1 = clip_x1;
  if ((c >> 24) == 255U) { for (int32_t x = x0; x < x1; x++) cv[y * 800 + x] = c; }
  else
  {
    int32_t a = (256 * (int32_t)(c >> 24)) / 255;
    if (a <= 0) return;
    c |= 0xFF000000U;
    for (int32_t x = x0; x < x1; x++) cv[y * 800 + x] = col_mix(cv[y * 800 + x], c, a);
  }
}

static void box(int32_t x, int32_t y, int32_t w, int32_t h, uint32_t c)
{
  for (int32_t j = 0; j < h; j++) hspan(x, x + w, y + j, c);
}

/* Paint the row described by sp_l/sp_r: solid middle, blended ends. */
static void aa_row(int32_t y, uint32_t c)
{
  float   lmin = 9999.0f, lmax = -9999.0f, rmin = 9999.0f, rmax = -9999.0f;
  int32_t empty = 0;

  for (int32_t k = 0; k < 4; k++)
  {
    if (sp_r[k] <= sp_l[k]) { empty = 1; continue; }
    if (sp_l[k] < lmin) lmin = sp_l[k];
    if (sp_l[k] > lmax) lmax = sp_l[k];
    if (sp_r[k] < rmin) rmin = sp_r[k];
    if (sp_r[k] > rmax) rmax = sp_r[k];
  }
  if (rmax <= lmin) return;

  int32_t lo = (int32_t)floorf(lmin), hi = (int32_t)ceilf(rmax);
  int32_t s0 = (int32_t)ceilf(lmax),  s1 = (int32_t)floorf(rmin);
  if (empty != 0 || s1 <= s0) { s0 = hi; s1 = hi; }

  for (int32_t x = lo; x < hi; x++)
  {
    if (x == s0) { hspan(s0, s1, y, c); x = s1 - 1; continue; }
    float cov = 0.0f;
    for (int32_t k = 0; k < 4; k++)
    {
      float a = (sp_l[k] > (float)x) ? sp_l[k] : (float)x;
      float b = (sp_r[k] < (float)(x + 1)) ? sp_r[k] : (float)(x + 1);
      if (b > a) cov += b - a;
    }
    px(x, y, c, (int32_t)(cov * 64.0f));
  }
}

/* Ellipse with an optional tilt: slope s shears it, for swinging cymbals. */
static void ell(float cx, float cy, float rx, float ry, float s, uint32_t c)
{
  if (rx <= 0.5f || ry <= 0.5f) return;
  float   ext = sqrtf(ry * ry + s * s * rx * rx);
  float   iy2 = 1.0f / (ry * ry);
  float   qa  = 1.0f / (rx * rx) + s * s * iy2;
  int32_t y1  = (int32_t)ceilf(cy + ext);

  for (int32_t y = (int32_t)floorf(cy - ext); y < y1; y++)
  {
    for (int32_t k = 0; k < 4; k++)
    {
      float dy  = (float)y + 0.125f + 0.25f * (float)k - cy;
      float mid = s * dy * iy2 / qa;
      float d   = mid * mid - (dy * dy * iy2 - 1.0f) / qa;
      float h   = (d > 0.0f) ? sqrtf(d) : 0.0f;
      sp_l[k] = cx + mid - h;
      sp_r[k] = cx + mid + h;
    }
    aa_row(y, c);
  }
}

/* Rounded rectangle with a vertical gradient. */
static void rr(int32_t x, int32_t y, int32_t w, int32_t h, int32_t rad, uint32_t c0, uint32_t c1)
{
  float r = (float)rad;
  for (int32_t j = 0; j < h; j++)
  {
    for (int32_t k = 0; k < 4; k++)
    {
      float fy = (float)j + 0.125f + 0.25f * (float)k;
      float d  = 0.0f;
      if (fy < r) d = r - fy;
      else if (fy > (float)h - r) d = fy - ((float)h - r);
      float ins = r - sqrtf(r * r - d * d);
      sp_l[k] = (float)x + ins;
      sp_r[k] = (float)(x + w) - ins;
    }
    aa_row(y + j, (c0 == c1) ? c0 : col_mix(c0, c1, (j * 256) / h));
  }
}

/* Solid triangle; dir 1 points right, -1 left. */
static void tri(int32_t cx, int32_t cy, int32_t s, int32_t dir, uint32_t c)
{
  for (int32_t j = -s; j < s; j++)
  {
    for (int32_t k = 0; k < 4; k++)
    {
      float fy  = (float)j + 0.125f + 0.25f * (float)k;
      float len = ((float)s - ((fy < 0.0f) ? -fy : fy)) * 1.6f;
      float bx  = (float)cx - (float)(dir * s) * 0.75f;
      sp_l[k] = (dir > 0) ? bx : bx - len;
      sp_r[k] = (dir > 0) ? bx + len : bx;
    }
    aa_row(cy + j, c);
  }
}

/* Thick straight line, for stands and legs. Mostly vertical ones. */
static void leg(int32_t x0, int32_t y0, int32_t x1, int32_t y1, float th, uint32_t c)
{
  for (int32_t y = y0; y < y1; y++)
  {
    for (int32_t k = 0; k < 4; k++)
    {
      float t = ((float)(y - y0) + 0.125f + 0.25f * (float)k) / (float)(y1 - y0);
      float m = (float)x0 + (float)(x1 - x0) * t;
      sp_l[k] = m - th * 0.5f;
      sp_r[k] = m + th * 0.5f;
    }
    aa_row(y, c);
  }
}

/* The fonts are plain ASCII, so four unused codes stand for the Estonian
   letters: { = A umlaut, | = O umlaut, } = U umlaut, ~ = O tilde. */
static void text(int32_t x, int32_t y, const sFONT *f, const char *s, uint32_t c)
{
  int32_t w = (int32_t)f->Width, h = (int32_t)f->Height, bpr = (w + 7) / 8;
  int32_t n = (int32_t)strlen(s), d = (w >= 14) ? 3 : 2;

  for (int32_t i = 0; i < n; i++)
  {
    int32_t ch = (int32_t)s[i], top = -1, gx = x + i * w;
    int32_t gl = (ch == '{') ? 'A' : (ch == '}') ? 'U' : (ch == '|' || ch == '~') ? 'O' : ch;
    int32_t o = (gl - 32) * h * bpr;
    for (int32_t j = 0; j < h; j++)
      for (int32_t b = 0; b < w; b++)
        if ((((int32_t)f->table[o + j * bpr + b / 8] << (b % 8)) & 0x80) != 0)
        {
          px(gx + b, y + j, c, 256);
          if (top < 0) top = j;
        }
    if (gl == ch) continue;
    int32_t my = y + top - d - 1, mx = gx + w / 2;
    if (ch == '~')
    {
      box(mx - 2 * d, my + 1, d, d - 1, c);
      box(mx - d, my, d, d - 1, c);
      box(mx, my + 1, d, d - 1, c);
      box(mx + d, my, d, d - 1, c);
    }
    else
    {
      box(mx - d - 1, my, d, d, c);
      box(mx + 1, my, d, d, c);
    }
  }
}

static void ctext(int32_t x, int32_t y, int32_t w, const sFONT *f, const char *s, uint32_t c)
{
  text(x + (w - (int32_t)strlen(s) * (int32_t)f->Width) / 2, y, f, s, c);
}

/* ---- components ---- */

static void card(int32_t x, int32_t y, int32_t w, int32_t h, const char *title)
{
  rr(x, y + 3, w, h, 12, 0x70000000U, 0x70000000U);
  rr(x, y, w, h, 12, C_EDGE, C_EDGE);
  rr(x + 1, y + 1, w - 2, h - 2, 11, col_mix(C_CARD, C_WHT, 12), C_CARD);
  text(x + 16, y + 11, &Font16, title, C_MUT);
}

/* The body is 4 px shorter than the widget, to leave room for the shadow. */
static void button(int32_t x, int32_t y, int32_t w, int32_t h, uint32_t col, int32_t down)
{
  int32_t bh = h - 4, by = y + ((down != 0) ? 2 : 0);
  uint32_t c = (down != 0) ? col_mix(col, C_WHT, 70) : col;
  if (down == 0) rr(x, y + 4, w, bh, 9, 0x80000000U, 0x80000000U);
  rr(x, by, w, bh, 9, col_mix(c, C_WHT, 90), col_mix(c, C_BLK, 90));
  rr(x + 1, by + 1, w - 2, bh - 2, 8, col_mix(c, C_WHT, 26), col_mix(c, C_BLK, 46));
}

enum { I_NONE = 0, I_PLAY, I_REC, I_STOP, I_MENU, I_ON, I_OFF, I_MINUS, I_PLUS, I_POWER };

static void icon(int32_t id, float cx, float cy, uint32_t c, uint32_t behind)
{
  int32_t x = (int32_t)cx, y = (int32_t)cy;
  switch (id)
  {
    case I_PLAY:  tri(x, y, 13, 1, c); break;
    case I_REC:   ell(cx, cy, 12.0f, 12.0f, 0.0f, c); break;
    case I_STOP:  rr(x - 11, y - 11, 22, 22, 3, c, c); break;
    case I_MENU:
      rr(x - 13, y - 11, 26, 5, 2, c, c);
      rr(x - 13, y - 2,  26, 5, 2, c, c);
      rr(x - 13, y + 7,  26, 5, 2, c, c);
      break;
    case I_ON:
      ell(cx, cy, 15.0f, 15.0f, 0.0f, col_alpha(c, 70));
      ell(cx, cy, 9.0f, 9.0f, 0.0f, c);
      break;
    case I_OFF:   ell(cx, cy, 9.0f, 9.0f, 0.0f, C_WELL); break;
    case I_PLUS:
      rr(x - 15, y - 3, 30, 6, 2, c, c);
      rr(x - 3, y - 15, 6, 30, 2, c, c);
      break;
    case I_MINUS: rr(x - 15, y - 3, 30, 6, 2, c, c); break;
    case I_POWER:
      ell(cx, cy + 1.0f, 15.0f, 15.0f, 0.0f, c);
      ell(cx, cy + 1.0f, 11.0f, 11.0f, 0.0f, behind);
      box(x - 6, y - 17, 12, 13, behind);
      rr(x - 2, y - 18, 4, 17, 2, c, c);
      break;
    default: break;
  }
}

/* Icon and label: side by side on wide buttons, stacked on squarer ones. */
static void ibutton(int32_t x, int32_t y, int32_t w, int32_t h, uint32_t col, int32_t down,
                    int32_t ic, uint32_t icol, const char *s, const sFONT *f, uint32_t tcol)
{
  int32_t cx = x + w / 2, cy = y + h / 2 - 2 + ((down != 0) ? 2 : 0);
  int32_t tw = (int32_t)strlen(s) * (int32_t)f->Width, th = (int32_t)f->Height;

  button(x, y, w, h, col, down);
  if (ic == I_NONE)      ctext(x, cy - th / 2 + 1, w, f, s, tcol);
  else if (tw == 0)      icon(ic, (float)cx, (float)cy, icol, col);
  else if (tw + 56 <= w)
  {
    int32_t x0 = cx - (tw + 42) / 2;
    icon(ic, (float)(x0 + 15), (float)cy, icol, col);
    text(x0 + 42, cy - th / 2 + 1, f, s, tcol);
  }
  else
  {
    icon(ic, (float)cx, (float)(cy - 14), icol, col);
    ctext(x, cy + 14, w, f, s, tcol);
  }
}

/* pos = 0..1000. SLIDER_PAD is the knob radius plus its margin. */
enum { SLIDER_PAD = 28 };

static void slider(int32_t x, int32_t y, int32_t w, int32_t h, int32_t pos, uint32_t col)
{
  int32_t cy = y + h / 2 - 1, kx = x + SLIDER_PAD + (pos * (w - 2 * SLIDER_PAD)) / 1000;
  rr(x + 12, cy - 9, w - 24, 18, 9, C_WELL, C_WELL);
  rr(x + 12, cy - 9, kx - x, 18, 9, col_mix(col, C_WHT, 50), col);
  ell((float)kx, (float)cy + 3.0f, 27.0f, 27.0f, 0.0f, 0x70000000U);
  ell((float)kx, (float)cy, 26.0f, 26.0f, 0.0f, C_TXT);
  ell((float)kx, (float)cy, 12.0f, 12.0f, 0.0f, col);
}

static const int32_t seg_mask[10] = { 0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F };

static void seg_digit(int32_t x, int32_t y, int32_t w, int32_t h, int32_t d, uint32_t col)
{
  int32_t  t = 11, m = (h - t) / 2;
  int32_t  mask = (d < 0) ? 0 : seg_mask[d];
  uint32_t off = 0xFF1C2028U;
  rr(x + 7, y, w - 14, t, 5, ((mask & 1) != 0) ? col : off, ((mask & 1) != 0) ? col : off);
  rr(x + w - t, y + 7, t, m - 3, 5, ((mask & 2) != 0) ? col : off, ((mask & 2) != 0) ? col : off);
  rr(x + w - t, y + m + 7, t, m - 3, 5, ((mask & 4) != 0) ? col : off, ((mask & 4) != 0) ? col : off);
  rr(x + 7, y + h - t, w - 14, t, 5, ((mask & 8) != 0) ? col : off, ((mask & 8) != 0) ? col : off);
  rr(x, y + m + 7, t, m - 3, 5, ((mask & 16) != 0) ? col : off, ((mask & 16) != 0) ? col : off);
  rr(x, y + 7, t, m - 3, 5, ((mask & 32) != 0) ? col : off, ((mask & 32) != 0) ? col : off);
  rr(x + 7, y + m, w - 14, t, 5, ((mask & 64) != 0) ? col : off, ((mask & 64) != 0) ? col : off);
}

/* ---- the kit ---- */

/* Where each instrument sits, in enum order KICK..RIDE. cx/cy/rx/ry describe
   the playing surface; depth is how far the shell shows below it. */
static const int32_t kit_cx[NUM_GRID] = { 400, 222,  72,  72, 315, 485, 622, 118, 682 };
static const int32_t kit_cy[NUM_GRID] = { 372, 340, 382, 270, 178, 178, 322, 176, 176 };
static const int32_t kit_rx[NUM_GRID] = {  88,  76,  62,  62,  74,  74, 104, 106, 106 };
static const int32_t kit_ry[NUM_GRID] = {  88,  33,  28,  28,  34,  34,  40,  36,  36 };
static const int32_t kit_dp[NUM_GRID] = {   0,  48,   0,   0,  50,  50,  96,   0,   0 };

#define ANIM_CYMBAL_MS 900
#define ANIM_DRUM_MS   320

static int32_t is_cymbal(int32_t i)
{
  return (i == PAD_HATC || i == PAD_HATO || i == PAD_CRASH || i == PAD_RIDE) ? 1 : 0;
}

/* Cylinder seen slightly from above, lit from the left, with chrome hoops. */
static void draw_shell(int32_t i)
{
  int32_t cx = kit_cx[i], cy = kit_cy[i], rx = kit_rx[i], ry = kit_ry[i], depth = kit_dp[i];
  uint32_t col = pads[i].color;

  for (int32_t dx = -rx; dx <= rx; dx++)
  {
    float    f  = (float)dx / ((float)rx + 0.5f);
    float    g  = f + 0.35f;                       /* highlight left of centre */
    float    fy = (float)cy + (float)ry * sqrtf(1.0f - f * f);
    int32_t  y  = (int32_t)fy;
    int32_t  fr = (int32_t)((fy - (float)y) * 256.0f);
    int32_t  t  = (int32_t)(g * g * 190.0f);
    uint32_t c  = (t < 60) ? col_mix(C_WHT, col, 150 + t + t / 2)
                           : col_mix(col, C_BLK, (t > 260) ? 200 : (t - 60));
    uint32_t h  = col_mix(COL_CHROME, 0xFF202020U, (t > 230) ? 230 : t);
    box(cx + dx, y, 1, depth, c);
    box(cx + dx, y + 1, 1, 6, h);
    box(cx + dx, y + depth - 5, 1, 5, h);
    px(cx + dx, y + depth, h, fr);
  }
  for (int32_t k = -2; k <= 2; k++)                /* tension lugs */
  {
    int32_t dx = (k * rx * 2) / 5;
    float   f  = (float)dx / (float)rx;
    int32_t y  = cy + (int32_t)((float)ry * sqrtf(1.0f - f * f));
    box(cx + dx - 1, y + 6, 3, depth - 10, COL_STEEL);
    rr(cx + dx - 4, y + depth / 2 - 6, 9, 14, 3, C_WHT, COL_STEEL);
  }
  ell((float)cx + 0.5f, (float)cy, (float)rx + 0.5f, (float)ry, 0.0f, COL_CHROME);
}

/* Upright tube with a tripod foot. */
static void draw_stand(int32_t x, int32_t y0, int32_t y1)
{
  leg(x, y1 - 30, x - 28, y1, 4.0f, COL_STEEL);
  leg(x, y1 - 30, x + 28, y1, 4.0f, COL_STEEL);
  leg(x, y1 - 30, x + 4, y1 + 5, 4.0f, COL_STEEL);
  box(x - 2, y0, 5, y1 - 10 - y0, COL_STEEL);
  box(x - 1, y0, 2, y1 - 10 - y0, COL_CHROME);
  rr(x - 5, (y0 + y1) / 2, 11, 12, 3, COL_CHROME, COL_STEEL);
}

/* Stage, hardware and shells: everything a hit does not change. */
static void scene_kit(void)
{
  int32_t cx, cy;
  float   r;

  for (int32_t y = 118; y < 412; y++) hspan(0, 800, y, col_mix(0xFF0B0D14U, 0xFF2A2F45U, ((y - 118) * 256) / 294));
  for (int32_t k = 0; k < 10; k++)                 /* spotlights */
  {
    ell(210.0f, 150.0f, 330.0f - 30.0f * (float)k, 230.0f - 21.0f * (float)k, 0.0f, 0x0A6F86FFU);
    ell(600.0f, 150.0f, 330.0f - 30.0f * (float)k, 230.0f - 21.0f * (float)k, 0.0f, 0x0AFF8A50U);
  }
  for (int32_t y = 412; y < 480; y++) hspan(0, 800, y, col_mix(0xFF332114U, 0xFF7A5232U, ((y - 412) * 256) / 68));
  for (int32_t k = -9; k <= 9; k++)                /* floor boards */
    leg(400 + k * 52, 412, 400 + k * 78, 480, 1.5f, 0x60000000U);
  ell(400.0f, 452.0f, 372.0f, 34.0f, 0.0f, 0xFF4A1420U);      /* rug */
  ell(400.0f, 452.0f, 364.0f, 30.0f, 0.0f, 0xFFB98A48U);
  ell(400.0f, 452.0f, 360.0f, 28.0f, 0.0f, 0xFF5E1A28U);

  draw_stand(kit_cx[PAD_CRASH] + 42, kit_cy[PAD_CRASH], 440);
  draw_stand(kit_cx[PAD_RIDE]  + 76, kit_cy[PAD_RIDE],  452);
  draw_stand(kit_cx[PAD_HATC],  kit_cy[PAD_HATO] - 40, 468);
  draw_stand(kit_cx[PAD_SNARE], kit_cy[PAD_SNARE] + 40, 466);

  /* shadows on the rug, tom mount, floor tom legs, kick spurs */
  ell(400.0f, 466.0f, 118.0f, 9.0f, 0.0f, 0x70000000U);
  ell((float)kit_cx[PAD_TOM3], 464.0f, 112.0f, 11.0f, 0.0f, 0x70000000U);
  box(396, 190, 8, 100, COL_STEEL);
  box(398, 190, 3, 100, COL_CHROME);
  rr(376, 212, 48, 9, 4, C_WHT, COL_STEEL);
  cx = kit_cx[PAD_TOM3];
  rr(cx - 100, 370, 6, 100, 3, COL_CHROME, COL_STEEL);
  rr(cx + 94,  370, 6, 100, 3, COL_CHROME, COL_STEEL);
  rr(cx - 3,   440, 6, 36, 3, COL_CHROME, COL_STEEL);
  leg(334, 420, 302, 472, 5.0f, COL_CHROME);
  leg(466, 420, 498, 472, 5.0f, COL_CHROME);

  cx = kit_cx[PAD_KICK]; cy = kit_cy[PAD_KICK]; r = (float)kit_rx[PAD_KICK];
  ell((float)cx, (float)cy, r + 9.0f, r + 9.0f, 0.0f, COL_INK);
  ell((float)cx, (float)cy, r + 8.0f, r + 8.0f, 0.0f, col_mix(pads[PAD_KICK].color, C_WHT, 60));
  ell((float)cx, (float)cy + 1.0f, r + 7.0f, r + 7.0f, 0.0f, pads[PAD_KICK].color);
  ell((float)cx, (float)cy, r + 2.0f, r + 2.0f, 0.0f, COL_CHROME);
  for (int32_t k = 0; k < 8; k++)                  /* claws */
  {
    float a = 0.3927f + 0.7854f * (float)k;
    ell((float)cx + (r + 5.0f) * cosf(a), (float)cy + (r + 5.0f) * sinf(a), 5.0f, 5.0f, 0.0f, COL_CHROME);
  }

  draw_shell(PAD_TOM1); draw_shell(PAD_TOM2); draw_shell(PAD_TOM3); draw_shell(PAD_SNARE);

  /* bottom hats: a wide gap reads as open, a sliver as closed */
  ell((float)kit_cx[PAD_HATO], (float)kit_cy[PAD_HATO] + 15.0f, 62.0f, 24.0f, 0.0f, 0xFF7A5A18U);
  ell((float)kit_cx[PAD_HATC], (float)kit_cy[PAD_HATC] + 4.0f,  62.0f, 28.0f, 0.0f, 0xFF7A5A18U);
}

static void draw_cue(float cx, float cy, float rx, float ry, float s, int32_t cue)
{
  float p = (float)cue / 20.0f;
  ell(cx, cy, rx * p, ry * p, s, col_alpha(C_BLU, 90 + cue * 6));
  ell(cx, cy, rx * p * 0.8f, ry * p * 0.8f, s, col_alpha(0xFF9CC4FFU, 60 + cue * 5));
}

/* One playing surface, t ms after a hit of strength vel. Cymbals swing on
   their stand, drum heads flash and send a ripple to the rim. During a lesson
   cue 1..20 fills the surface outwards from the middle: full means hit it. */
static void draw_surface(int32_t i, int32_t t, int32_t vel, int32_t cue)
{
  float    cx = (float)kit_cx[i], cy = (float)kit_cy[i], rx = (float)kit_rx[i], ry = (float)kit_ry[i];
  float    v  = (float)vel / 127.0f;
  uint32_t face, edge;
  int32_t  glow;

  if (is_cymbal(i) != 0)
  {
    float ft = (float)t;
    float s  = 0.0f;
    if (vel != 0) s = 0.30f * v * sinf(ft * 0.030f) * expf(ft * -0.0045f);
    glow = (vel != 0 && t < 380) ? 256 - (t * 256) / 380 : 0;
    face = col_mix(pads[i].color, COL_HOT, glow);
    edge = col_mix(0xFF8A6418U, C_WHT, glow);
    ell(cx, cy, rx, ry, s, edge);
    for (int32_t k = 1; k <= 6; k++)               /* lathe grooves */
      ell(cx, cy, rx - (float)k * rx / 15.0f, ry - (float)k * ry / 15.0f, s,
          ((k & 1) != 0) ? face : col_mix(face, edge, 90));
    ell(cx - rx * 0.32f, cy - ry * 0.30f, rx * 0.26f, ry * 0.20f, s, 0x40FFFFFFU);
    ell(cx, cy - ry * 0.32f, rx * 0.20f, ry * 0.24f, s, col_mix(face, edge, 120));
    ell(cx, cy - ry * 0.38f, rx * 0.13f, ry * 0.14f, s, col_mix(face, C_WHT, 140));
    if (cue > 0) draw_cue(cx, cy, rx - 5.0f, ry - 3.0f, s, cue);
    ctext(kit_cx[i] - 60, kit_cy[i] + 1, 120, &Font16, pads[i].name, COL_INK);
  }
  else
  {
    glow = (vel != 0 && t < ANIM_DRUM_MS) ? 256 - (t * 256) / ANIM_DRUM_MS : 0;
    face = col_mix(COL_HEAD, COL_HOT, glow);
    edge = col_mix(COL_HEAD_RIM, C_WHT, glow);
    for (int32_t k = 0; k < 6; k++)                /* shaded towards the rim */
      ell(cx, cy, rx - 4.0f - (float)k * rx / 28.0f, ry - 3.0f - (float)k * ry / 28.0f, 0.0f,
          col_mix(edge, face, (k == 5) ? 256 : 50 * k));
    if (glow > 0)
    {
      float p = 0.25f + 0.65f * (float)(256 - glow) / 256.0f;
      ell(cx, cy, rx * p, ry * p, 0.0f, col_alpha(C_ACC, (glow * 170) / 256));
      ell(cx, cy, rx * p - 7.0f, ry * p - 7.0f * ry / rx, 0.0f, face);
    }
    if (cue > 0) draw_cue(cx, cy, rx - 5.0f, ry - 4.0f, 0.0f, cue);
    ctext(kit_cx[i] - 60, kit_cy[i] - 8, 120, &Font16, pads[i].name, COL_INK);
  }
}

/* Nearest instrument, with some slop around the small ones. Its shell counts
   as part of a drum. */
static int32_t DrumPad_HitTest(int32_t tx, int32_t ty)
{
  int32_t best = 295, hit = -1;                    /* 256 = exactly on the edge */

  if (ty < 118) return -1;
  for (int32_t i = 0; i < (int32_t)NUM_GRID; i++)
  {
    int32_t hh = kit_ry[i] + kit_dp[i] / 2;
    int32_t dx = tx - kit_cx[i];
    int32_t dy = ty - (kit_cy[i] + kit_dp[i] / 2);
    if (dx < 0) dx = -dx;
    if (dy < 0) dy = -dy;
    dx = dx * 256 / kit_rx[i];
    dy = dy * 256 / hh;
    if (dy > dx) dx = dy;
    if (dx < best) { best = dx; hit = i; }
  }
  return hit;
}

/* ---- pages and widgets ---- */

/* PG_SUB marks widgets shared by every page below the menu. */
enum { PG_HOME = 0, PG_DRUMS, PG_LOOPER, PG_TEMPO, PG_LESSONS, PG_PRACTICE, PG_KITS, PG_SOUND, PG_SUB };

enum { W_MENU = 0,       W_INFO, W_HOME, W_KITNAME, W_CLICK, W_LOOP, W_STOP, W_VOLDN, W_VOLUP, W_BEATS,
       W_POWER, W_GO0, W_GO1, W_GO2, W_GO3, W_GO4, W_GO5, W_TIMELINE, W_LOOP2, W_STOP2,
       W_CLEAR, W_BARS1, W_BARS2, W_BARS4, W_CLICK3, W_BPM, W_BPMDN, W_BPMUP, W_CLICK2,
       W_BPMBAR, W_PULSE,
       W_CLK0, W_CLK1, W_CLK2, W_CLK3, W_CVOL, W_CVOLBAR, W_GRV0, W_GRV1, W_GRV2, W_GRV3, W_GRV4, W_GRV5, W_GRV6, W_GRV7,
       W_GRV8, W_GRV9, W_GRID, W_DEMO, W_PRACT, W_STOP3, W_BAND, W_BPMDN2, W_BPMVAL,
       W_BPMUP2, W_SCORE, W_KIT0, W_KIT1, W_KIT2, W_KIT3, W_KIT4, W_KIT5, W_KIT6, W_KIT7,
       W_KIT8, W_KIT9, W_KIT10, W_KIT11, W_KIT12, W_KIT13, W_VOLDN2, W_VOLBAR, W_VU,
       W_VOLUP2, W_MUS0, W_MUS1, W_MUS2, W_MUS3, W_LCD0, W_LCD1, W_LCD2, W_LCD3, W_DIAG,
       NUM_WID };
#define W_KITLAST W_KIT13
#define W_GRVLAST W_GRV9

/* page, x, y, w, h - in enum order */
static const int32_t wid[NUM_WID * 5] = {
  PG_SUB,        8,   6, 150,  66,    PG_SUB,      400,   6, 392,  66,
  PG_DRUMS,      8,   6,  96,  92,    PG_DRUMS,    110,   6, 150,  92,
  PG_DRUMS,    266,   6, 106,  92,    PG_DRUMS,    378,   6, 134,  92,
  PG_DRUMS,    518,   6,  96,  92,    PG_DRUMS,    620,   6,  82,  92,
  PG_DRUMS,    708,   6,  84,  92,    PG_DRUMS,      8, 102, 784,  12,
  PG_HOME,     600,   6, 192,  66,    PG_HOME,       8,  84, 256, 190,
  PG_HOME,     272,  84, 256, 190,    PG_HOME,     536,  84, 256, 190,
  PG_HOME,       8, 280, 256, 190,    PG_HOME,     272, 280, 256, 190,
  PG_HOME,     536, 280, 256, 190,    PG_LOOPER,    24, 120, 752, 100,
  PG_LOOPER,     8, 242, 308, 112,    PG_LOOPER,   324, 242, 228, 112,
  PG_LOOPER,   560, 242, 232, 112,    PG_LOOPER,   110, 362, 142, 110,
  PG_LOOPER,   260, 362, 142, 110,    PG_LOOPER,   410, 362, 142, 110,
  PG_LOOPER,   560, 362, 232, 110,    PG_TEMPO,   24,  84, 216, 124,
  PG_TEMPO,  256,  84, 150, 124,    PG_TEMPO,  414,  84, 150, 124,
  PG_TEMPO,  572,  84, 220, 124,    PG_TEMPO,   16, 212, 768,  64,
  PG_TEMPO,   16, 440, 768,  30,
  PG_TEMPO,    8, 282, 190,  80,
  PG_TEMPO,  206, 282, 190,  80,
  PG_TEMPO,  404, 282, 190,  80,
  PG_TEMPO,  602, 282, 190,  80,
  PG_TEMPO,   16, 370, 190,  62,
  PG_TEMPO,  210, 370, 574,  62,
    PG_LESSONS,    8,  84, 152, 190,
  PG_LESSONS,  166,  84, 152, 190,    PG_LESSONS,  324,  84, 152, 190,
  PG_LESSONS,  482,  84, 152, 190,    PG_LESSONS,  640,  84, 152, 190,
  PG_LESSONS,    8, 280, 152, 190,    PG_LESSONS,  166, 280, 152, 190,
  PG_LESSONS,  324, 280, 152, 190,    PG_LESSONS,  482, 280, 152, 190,
  PG_LESSONS,  640, 280, 152, 190,    PG_PRACTICE,  24,  92, 752, 186,
  PG_PRACTICE,   8, 294, 230,  88,    PG_PRACTICE, 246, 294, 300,  88,
  PG_PRACTICE, 554, 294, 238,  88,    PG_PRACTICE,   8, 388, 190,  86,
  PG_PRACTICE, 206, 388, 106,  86,    PG_PRACTICE, 318, 388, 116,  86,
  PG_PRACTICE, 440, 388, 106,  86,    PG_PRACTICE, 554, 388, 238,  86,
  PG_KITS,       8,  84, 152, 125,    PG_KITS,     166,  84, 152, 125,
  PG_KITS,     324,  84, 152, 125,    PG_KITS,     482,  84, 152, 125,
  PG_KITS,     640,  84, 152, 125,    PG_KITS,       8, 215, 152, 125,
  PG_KITS,     166, 215, 152, 125,    PG_KITS,     324, 215, 152, 125,
  PG_KITS,     482, 215, 152, 125,    PG_KITS,     640, 215, 152, 125,
  PG_KITS,       8, 346, 152, 125,    PG_KITS,     166, 346, 152, 125,
  PG_KITS,     324, 346, 152, 125,    PG_KITS,     482, 346, 152, 125,
  PG_SOUND,     20, 114, 120,  92,    PG_SOUND,    148, 112, 504,  72,
  PG_SOUND,    168, 184, 464,  20,    PG_SOUND,    660, 114, 120,  92,
  PG_SOUND,     20, 258,  86,  92,    PG_SOUND,    111, 258,  86,  92,
  PG_SOUND,    202, 258,  86,  92,    PG_SOUND,    293, 258,  86,  92,
  PG_SOUND,    420, 258,  86,  92,    PG_SOUND,    511, 258,  86,  92,
  PG_SOUND,    602, 258,  86,  92,    PG_SOUND,    693, 258,  86,  92,
  PG_SOUND,     24, 410, 752,  52,
};

static const uint32_t lane_col[NUM_PADS] = {
  0xFFE5484DU, 0xFFFF9238U, 0xFFF2D04AU, 0xFFB9D94AU, 0xFF4CC38AU, 0xFF3FB6C9U,
  0xFF4C8DF0U, 0xFFB07CF0U, 0xFFE57BC0U, 0xFFFFC08AU, 0xFF9AA6BCU
};

static int32_t  ui_page = PG_DRUMS;
static int32_t  ui_now;
static int32_t  press_id = -1;
static int32_t  press_until;
static int32_t  beat_idx = -1;        /* -1 = nothing running */
static int32_t  beat_total = 4;
static int32_t  beat_tick;
static int32_t  vu_level;             /* 0..24 bars */
static int32_t  pwr_hold;             /* 0..16, how long the power key has been held */
static int32_t  pwr_tip;              /* tick until which to explain the power key */

static int32_t on_page(int32_t k)
{
  return (wid[k * 5] == ui_page || (wid[k * 5] == PG_SUB && ui_page > PG_DRUMS)) ? 1 : 0;
}

/* 8 right on the beat, fading to 0 */
static int32_t pulse(void)
{
  int32_t p = 8 - (ui_now - beat_tick) / 32;
  return (beat_idx < 0 || p < 0) ? 0 : p;
}

static int32_t playhead(void)
{
  if (loop_len == 0U || loop_state == LOOP_OFF) return -1;
  return (int32_t)((loop_pos * 736U) / loop_len);
}

/* 0 = no lesson, 1 = counting in, 2 = demo, 3 = playing along */
static int32_t grv_phase(void)
{
  if (grv_state == GRV_OFF) return 0;
  return (grv_t < 0) ? 1 : (grv_state == GRV_DEMO) ? 2 : 3;
}

static int32_t shown_judge(void)
{
  return (grv_state == GRV_PLAY && ui_now - judge_tick < 700) ? judge : J_NONE;
}

static int32_t grid_step(void)
{
  if (grv_state == GRV_OFF || grv_t < 0) return -1;
  int32_t bar = grv_bar(), steps = grooves[grv_sel].steps;
  return (((grv_t % bar) * steps) / bar) % steps;
}

/* Everything a widget shows, folded into one number. The main loop redraws a
   widget when this changes, so no action has to know what it affects. */
static int32_t ui_state(int32_t k)
{
  int32_t s = 0;
  int32_t loop = (int32_t)loop_state + (int32_t)loop_n * 8;

  if (k >= W_GRV0 && k <= W_GRVLAST) s = (grv_sel == k - W_GRV0) ? 1 : 0;
  else if (k >= W_KIT0 && k <= W_KITLAST) s = ((int32_t)kit_index == k - W_KIT0) ? 1 : 0;
  else if (k >= W_MUS0 && k <= W_MUS3) s = ((in_present != 0) ? 2 : 0) + ((music_level == k - W_MUS0) ? 1 : 0);
  else if (k >= W_LCD0 && k <= W_LCD3) s = (lcd_level == k - W_LCD0) ? 1 : 0;
  else switch (k)
  {
    case W_INFO:     s = pulse() + loop_state * 16 + (int32_t)kit_index * 64 + (int32_t)click_bpm * 1024 +
                         ((beat_idx == 0) ? 1 << 20 : 0) + grv_phase() * (1 << 21) +
                         shown_judge() * (1 << 23); break;
    case W_KITNAME:  s = (int32_t)kit_index + grv_phase() * 16 + shown_judge() * 64 + grv_sel * 512; break;
    case W_CLICK:    s = click_on + (int32_t)click_bpm * 2; break;
    case W_CLICK2:
    case W_CLICK3:   s = click_on; break;
    case W_LOOP:     s = loop; break;
    case W_LOOP2:    s = loop; break;
    case W_POWER:    s = pwr_hold + ((ui_now < pwr_tip) ? 32 : 0); break;
    case W_STOP:
    case W_STOP2:
    case W_STOP3:    s = (loop_state != LOOP_OFF || grv_state != GRV_OFF) ? 1 : 0; break;
    case W_GRID:     s = grid_step() + 1 + grv_sel * 64; break;
    case W_DEMO:     s = (grv_state == GRV_DEMO) ? 1 : 0; break;
    case W_PRACT:    s = (grv_state == GRV_PLAY) ? 1 : 0; break;
    case W_BAND:     s = band_on; break;
    case W_BPMVAL:   s = (int32_t)click_bpm; break;
    case W_SCORE:    s = sc_perfect + sc_good * 32 + sc_miss * 1024 + sc_extra * 32768; break;
    case W_VOLDN:
    case W_VOLUP:    s = (int32_t)master_vol; break;
    case W_VOLBAR:   s = (int32_t)master_vol; break;
    case W_BEATS:    s = beat_idx + 1 + beat_total * 64; break;
    case W_BPM:      s = (int32_t)click_bpm; break;
    case W_BPMBAR:   s = (int32_t)click_bpm; break;
    case W_CLK0:
    case W_CLK1:
    case W_CLK2:
    case W_CLK3:     s = (click_type == (uint32_t)(k - W_CLK0)) ? 1 : 0; break;
    case W_CVOL:
    case W_CVOLBAR:  s = (int32_t)click_vol; break;
    case W_PULSE:    s = pulse() + (beat_idx + 1) * 16; break;
    case W_TIMELINE: s = playhead() + 1 + loop * 1024 + loop_bars * (1 << 26); break;
    case W_BARS1:    s = (loop_bars == 1) ? 1 : 0; break;
    case W_BARS2:    s = (loop_bars == 2) ? 1 : 0; break;
    case W_BARS4:    s = (loop_bars == 4) ? 1 : 0; break;
    case W_CLEAR:    s = (loop_n != 0) ? 1 : 0; break;
    case W_VU:       s = vu_level; break;
    case W_DIAG:     s = (int32_t)(midi_count + midi_bytes + touch_ok * 3U + touch_rej * 5U + touch_dup * 7U + touch_stuck * 11U); break;
    default:         break;
  }
  return s * 2 + ((k == press_id && ui_now < press_until) ? 1 : 0);
}

static void draw_loop_button(int32_t x, int32_t y, int32_t w, int32_t h, int32_t down, const sFONT *f)
{
  uint32_t    col = C_BTN, ic = C_TXT;
  int32_t     id  = I_REC;
  const char *lbl = "SALVESTA";

  if      (loop_state == LOOP_REC)  { col = C_RED; lbl = fmt_u("SALV ", loop_n); }
  else if (loop_state == LOOP_ARM)  { col = C_ACC; lbl = fmt_u("OOTAB ", loop_n); }
  else if (loop_state == LOOP_PLAY) { col = C_GRN; lbl = fmt_u("M{NGIB ", loop_n); id = I_PLAY; }
  else if (loop_n != 0)             { lbl = "M{NGI"; id = I_PLAY; }
  else                              ic = C_RED;
  ibutton(x, y, w, h, col, down, id, ic, lbl, f, C_TXT);
}

static void draw_timeline(int32_t x, int32_t y, int32_t w, int32_t h)
{
  int32_t beats = (int32_t)click_beats * loop_bars, ph = playhead();
  int32_t idle  = (loop_n == 0U && loop_state == LOOP_OFF) ? 1 : 0;

  rr(x, y, w, h, 8, C_WELL, C_WELL);
  for (int32_t b = 1; b < beats && idle == 0; b++)
    box(x + 8 + (b * 736) / beats, y + 4, 1, h - 8, ((b % (int32_t)click_beats) == 0) ? 0xFF5A6478U : 0xFF262D3AU);
  if (loop_len != 0U)
    for (int32_t i = 0; i < (int32_t)loop_n; i++)
    {
      int32_t ex = x + 8 + (int32_t)((loop_evt[i].frame * 736U) / loop_len);
      int32_t ey = y + 6 + loop_evt[i].snd * 8;
      int32_t d  = ph - (ex - x - 8);
      rr(ex - 3, ey, 7, 7, 2, lane_col[loop_evt[i].snd], lane_col[loop_evt[i].snd]);
      if (ph >= 0 && d >= 0 && d < 24)             /* light up as it passes */
        ell((float)ex, (float)ey + 3.0f, 11.0f, 11.0f, 0.0f, col_alpha(C_WHT, 150 - d * 6));
    }
  if (idle != 0)
    ctext(x, y + h / 2 - 9, w, &Font20, "VAJUTA SALVESTA JA M{NGI TRUMME", C_MUT);
  if (ph >= 0)
  {
    uint32_t c = (loop_state == LOOP_REC) ? C_RED : C_ACC;
    for (int32_t k = 1; k < 24; k++)
      if (ph - k >= 0) box(x + 8 + ph - k, y + 2, 1, h - 4, col_alpha(c, 72 - k * 3));
    box(x + 7 + ph, y + 2, 3, h - 4, c);
  }
}

static const char *judge_name(int32_t j)
{
  return (j == J_PERFECT) ? "T{PNE" : (j == J_EARLY) ? "VARA" : (j == J_LATE) ? "HILJA" :
         (j == J_MISS) ? "VAHELE" : "LIIGNE";
}

static uint32_t judge_col(int32_t j)
{
  return (j == J_PERFECT) ? 0xFF5FE08FU : (j == J_EARLY || j == J_LATE) ? COL_HOT : 0xFFFF7078U;
}

static const char *phase_name(int32_t ph)
{
  return (ph == 1) ? "ALGAB" : (ph == 2) ? "KUULA" : "M{NGI";
}

static void draw_info(int32_t x, int32_t y, int32_t h)
{
  int32_t     cy = y + h / 2, p = pulse(), ph = grv_phase(), j = shown_judge();
  const char *st = (ph != 0) ? phase_name(ph) :
                   (loop_state == LOOP_REC) ? "SALV" : (loop_state == LOOP_ARM) ? "OOTAB" : "LOOP";
  uint32_t    lc = (ph == 1) ? C_ACC : (ph != 0) ? C_BLU :
                   (loop_state == LOOP_REC) ? C_RED : (loop_state == LOOP_ARM) ? C_ACC : C_GRN;
  const char *nm = (j != J_NONE) ? judge_name(j) : (ph != 0) ? grooves[grv_sel].name : kits[kit_index].name;

  if (loop_state != LOOP_OFF || ph != 0)
  {
    rr(x + 4, cy - 15, 72, 30, 15, lc, col_mix(lc, C_BLK, 60));
    ctext(x + 4, cy - 7, 72, &Font16, st, C_TXT);
  }
  text(x + 90, cy - 9, &Font20, nm, (j != J_NONE) ? judge_col(j) : C_TXT);
  text(x + 224, cy - 9, &Font20, fmt_u("", click_bpm), C_ACC);
  text(x + 274, cy - 7, &Font16, "BPM", C_MUT);
  if (p > 0)
    ell((float)x + 350.0f, (float)cy, 12.0f + (float)p, 12.0f + (float)p, 0.0f,
        col_alpha((beat_idx == 0) ? C_ACC : C_WHT, p * 16));
  ell((float)x + 350.0f, (float)cy, 11.0f, 11.0f, 0.0f,
      col_mix(C_BTN, (beat_idx == 0) ? C_ACC : C_WHT, p * 32));
}

/* Menu pictures, about 100 px wide */
static void menu_art(int32_t id, int32_t cx, int32_t cy)
{
  float x = (float)cx, y = (float)cy;
  switch (id)
  {
    case 0:                                        /* drum with sticks */
      rr(cx - 48, cy - 6, 96, 36, 10, 0xFFC83244U, 0xFF7A1220U);
      ell(x, y + 30.0f, 48.0f, 13.0f, 0.0f, 0xFF7A1220U);
      ell(x, y - 6.0f, 50.0f, 16.0f, 0.0f, COL_CHROME);
      ell(x, y - 6.0f, 45.0f, 13.0f, 0.0f, COL_HEAD);
      leg(cx - 52, cy - 44, cx - 6, cy - 6, 6.0f, 0xFFE0B070U);
      leg(cx + 52, cy - 44, cx + 6, cy - 6, 6.0f, 0xFFE0B070U);
      break;
    case 1:                                        /* pattern grid */
      for (int32_t j = 0; j < 3; j++)
        for (int32_t i = 0; i < 6; i++)
        {
          int32_t  on = (j == 2) ? 1 : (j == 0) ? ((i % 3 == 0) ? 1 : 0) : ((i == 1 || i == 4) ? 1 : 0);
          uint32_t c  = (on != 0) ? lane_col[j] : C_WELL;
          rr(cx - 58 + i * 20, cy - 38 + j * 25, 16, 21, 4, c, c);
        }
      break;
    case 2:                                        /* loop */
      ell(x, y, 42.0f, 42.0f, 0.0f, C_GRN);
      ell(x, y, 31.0f, 31.0f, 0.0f, 0xFF333B4DU);
      box(cx + 18, cy - 30, 24, 22, 0xFF3D4456U);
      tri(cx + 20, cy - 32, 15, 1, C_GRN);
      ell(x, y, 13.0f, 13.0f, 0.0f, C_RED);
      break;
    case 3:                                        /* metronome */
      for (int32_t j = 0; j < 78; j++)
        hspan(cx - 14 - (j * 24) / 78, cx + 14 + (j * 24) / 78, cy - 42 + j, col_mix(0xFFD89048U, 0xFF7A4418U, (j * 256) / 78));
      rr(cx - 42, cy + 34, 84, 10, 4, 0xFF9A5A24U, 0xFF5A3010U);
      leg(cx + 26, cy - 44, cx, cy + 30, 4.0f, C_TXT);
      ell(x + 17.0f, y - 18.0f, 8.0f, 8.0f, 0.0f, C_ACC);
      break;
    case 4:                                        /* cymbal */
      box(cx - 2, cy - 14, 5, 56, COL_CHROME);
      leg(cx, cy + 22, cx - 26, cy + 44, 4.0f, COL_CHROME);
      leg(cx, cy + 22, cx + 26, cy + 44, 4.0f, COL_CHROME);
      ell(x, y - 16.0f, 58.0f, 17.0f, -0.12f, 0xFF8A6418U);
      ell(x, y - 17.0f, 55.0f, 15.0f, -0.12f, COL_BRASS);
      ell(x, y - 17.0f, 34.0f, 9.0f, -0.12f, 0xFFC09030U);
      ell(x, y - 21.0f, 12.0f, 6.0f, -0.12f, 0xFFF0D080U);
      break;
    default:                                       /* faders */
      for (int32_t i = 0; i < 3; i++)
      {
        int32_t fx = cx - 38 + i * 38, fy = cy + ((i == 0) ? 8 : (i == 1) ? -22 : -4);
        rr(fx - 4, cy - 42, 8, 84, 4, C_WELL, C_WELL);
        rr(fx - 4, fy, 8, cy + 42 - fy, 4, C_BLU, C_BLU);
        rr(fx - 15, fy - 9, 30, 18, 5, C_TXT, 0xFFA8B0C0U);
      }
      break;
  }
}

static void draw_grid(int32_t x, int32_t y, int32_t w, int32_t h)
{
  const Groove_t *g = &grooves[grv_sel];
  int32_t steps = g->steps, cur = grid_step(), rows = 0, row = 0;
  int32_t gx = x + 106, cw = (w - 106) / steps, per = steps / 4;

  for (int32_t k = 0; k < (int32_t)NUM_GRID; k++) if (strlen(g->lane[k]) != 0) rows++;
  int32_t rh = (h - 20) / rows;
  if (rh > 56) rh = 56;

  for (int32_t s = 0; s < steps; s++)
  {
    if ((s % per) == 0) ctext(gx + s * cw, y, cw, &Font16, fmt_u("", (uint32_t)(s / per + 1)), C_MUT);
    if (s == cur) rr(gx + s * cw, y + 18, cw, rows * rh + 2, 6, 0x50FFFFFFU, 0x30FFFFFFU);
  }
  for (int32_t k = 0; k < (int32_t)NUM_GRID; k++)
  {
    if (strlen(g->lane[k]) == 0) continue;
    int32_t ry = y + 20 + row * rh;
    text(x, ry + rh / 2 - 8, &Font16, pads[k].name, lane_col[k]);
    for (int32_t s = 0; s < steps; s++)
    {
      int32_t  on = step_on(g->lane[k], s);
      uint32_t c  = (on != 0) ? lane_col[k] : ((s % per) == 0) ? 0xFF2E3746U : 0xFF181D28U;
      if (on != 0 && s == cur) c = C_WHT;
      rr(gx + s * cw + 2, ry + 2, cw - 4, rh - 4, 5, c, (on != 0) ? col_mix(c, C_BLK, 60) : c);
    }
    row++;
  }
}

static void ui_draw(int32_t k)
{
  int32_t x = wid[k * 5 + 1], y = wid[k * 5 + 2], w = wid[k * 5 + 3], h = wid[k * 5 + 4];
  int32_t down = (k == press_id && ui_now < press_until) ? 1 : 0;
  int32_t cy   = y + h / 2 - 2 + ((down != 0) ? 2 : 0), on;

  if (k >= W_GO0 && k <= W_GO5)
  {
    int32_t i = k - W_GO0;
    button(x, y, w, h, C_BTN, down);
    menu_art(i, x + w / 2, cy - 22);
    ctext(x, cy + 50, w, &Font24, (i == 0) ? "M{NGI" : (i == 1) ? "TUNNID" : (i == 2) ? "LOOPER" :
          (i == 3) ? "METRONOOM" : (i == 4) ? "KOMPLEKTID" : "HELI", C_TXT);
    return;
  }
  if (k >= W_GRV0 && k <= W_GRVLAST)
  {
    int32_t i = k - W_GRV0;
    on = (grv_sel == i) ? 1 : 0;
    button(x, y, w, h, (on != 0) ? C_ACC : C_BTN, down);
    ctext(x, cy - 58, w, &Font24, fmt_u("", (uint32_t)(i + 1)), (on != 0) ? C_TXT : C_MUT);
    ctext(x, cy - 10, w, &Font20, grooves[i].name, C_TXT);
    ctext(x, cy + 34, w, &Font16, fmt_u("BPM ", (uint32_t)grooves[i].bpm), (on != 0) ? C_TXT : C_MUT);
    return;
  }
  if (k >= W_KIT0 && k <= W_KITLAST)
  {
    on = ((int32_t)kit_index == k - W_KIT0) ? 1 : 0;
    ibutton(x, y, w, h, (on != 0) ? C_ACC : C_BTN, down, I_NONE, 0U, kits[k - W_KIT0].name, &Font20, C_TXT);
    return;
  }
  if (k >= W_MUS0 && k <= W_MUS3)
  {
    on = (in_present != 0 && music_level == k - W_MUS0) ? 1 : 0;
    ibutton(x, y, w, h, (on != 0) ? C_BLU : C_BTN, down, I_NONE, 0U,
            (k == W_MUS0) ? "V{LJAS" : (k == W_MUS1) ? "VAIKNE" : (k == W_MUS2) ? "KESKM" : "VALJU", &Font16,
            (in_present != 0) ? C_TXT : C_MUT);
    return;
  }
  if (k >= W_LCD0 && k <= W_LCD3)
  {
    ibutton(x, y, w, h, (lcd_level == k - W_LCD0) ? C_BLU : C_BTN, down, I_NONE, 0U,
            fmt_u("", lcd_levels[k - W_LCD0]), &Font20, C_TXT);
    return;
  }

  switch (k)
  {
    case W_INFO: draw_info(x, y, h); break;
    case W_MENU:
      ibutton(x, y, w, h, C_BTN, down, (ui_page == PG_PRACTICE) ? I_NONE : I_MENU, C_TXT,
              (ui_page == PG_PRACTICE) ? "< TUNNID" : "MEN}}", (ui_page == PG_PRACTICE) ? &Font16 : &Font24, C_TXT);
      break;
    case W_HOME: ibutton(x, y, w, h, C_BTN, down, I_MENU, C_TXT, "MEN}}", &Font16, C_TXT); break;
    case W_POWER:
      ibutton(x, y, w, h, col_mix(C_BTN, C_RED, pwr_hold * 16), down, I_POWER, C_TXT,
              (pwr_hold != 0 || ui_now < pwr_tip) ? "HOIA VEEL" : "V{LJA (HOIA)", &Font16, C_TXT);
      break;
    case W_KITNAME:
    {
      int32_t ph = grv_phase(), j = shown_judge();
      button(x, y, w, h, (ph != 0) ? 0xFF24304CU : C_BTN, down);
      ctext(x, cy - 28, w, &Font16, (ph != 0) ? phase_name(ph) : "KOMPLEKT", (ph != 0) ? C_TXT : C_MUT);
      ctext(x, cy + 2, w, &Font20, (j != J_NONE) ? judge_name(j) : (ph != 0) ? grooves[grv_sel].name : kits[kit_index].name,
            (j != J_NONE) ? judge_col(j) : C_ACC);
      break;
    }
    case W_CLICK:
      button(x, y, w, h, (click_on != 0) ? C_GRN : C_BTN, down);
      icon((click_on != 0) ? I_ON : I_OFF, (float)(x + 24), (float)(cy - 16), C_TXT, C_BTN);
      ctext(x + 34, cy - 25, w - 38, &Font20, fmt_u("", click_bpm), C_TXT);
      ctext(x, cy + 14, w, &Font16, "KLIKK", C_TXT);
      break;
    case W_CLICK2:
      ibutton(x, y, w, h, (click_on != 0) ? C_GRN : C_BTN, down, (click_on != 0) ? I_ON : I_OFF, C_TXT,
              (click_on != 0) ? "KLIKK SEES" : "KLIKK V{LJAS", &Font20, C_TXT);
      break;
    case W_CLICK3:
      ibutton(x, y, w, h, (click_on != 0) ? C_GRN : C_BTN, down, (click_on != 0) ? I_ON : I_OFF, C_TXT, "KLIKK", &Font24, C_TXT);
      break;
    case W_LOOP:  draw_loop_button(x, y, w, h, down, &Font16); break;
    case W_LOOP2: draw_loop_button(x, y, w, h, down, &Font24); break;
    case W_VOLDN:
    case W_VOLUP:
      button(x, y, w, h, C_BTN, down);
      icon((k == W_VOLDN) ? I_MINUS : I_PLUS, (float)(x + w / 2), (float)(cy - 14), C_TXT, C_BTN);
      ctext(x, cy + 16, w, &Font16, (k == W_VOLDN) ? "HELI" : fmt_u("", master_vol), (k == W_VOLDN) ? C_MUT : C_TXT);
      break;
    case W_VOLDN2:
    case W_BPMDN:
    case W_BPMDN2: ibutton(x, y, w, h, C_BTN, down, I_MINUS, C_TXT, "", &Font16, C_TXT); break;
    case W_VOLUP2:
    case W_BPMUP:
    case W_BPMUP2: ibutton(x, y, w, h, C_BTN, down, I_PLUS, C_TXT, "", &Font16, C_TXT); break;
    case W_BEATS:
      for (int32_t i = 0; i < beat_total; i++)
      {
        int32_t  x0 = x + (i * w) / beat_total, x1 = x + ((i + 1) * w) / beat_total;
        int32_t  first = ((i % (int32_t)click_beats) == 0) ? 1 : 0;
        uint32_t c = (i == beat_idx) ? ((first != 0) ? C_ACC : C_WHT) : (first != 0) ? 0xFF56607AU : 0xFF2C3442U;
        rr(x0 + 2, y + 2, x1 - x0 - 4, 8, 4, c, c);
      }
      break;
    case W_BPM:
    {
      int32_t v = (int32_t)click_bpm;
      rr(x, y, w, h, 10, C_WELL, C_WELL);
      seg_digit(x + 16,  y + 14, 52, 96, (v >= 100) ? v / 100 : -1, C_ACC);
      seg_digit(x + 82,  y + 14, 52, 96, (v / 10) % 10, C_ACC);
      seg_digit(x + 148, y + 14, 52, 96, v % 10, C_ACC);
      break;
    }
    case W_BPMBAR: slider(x, y, w, h, (((int32_t)click_bpm - 40) * 1000) / 200, C_ACC); break;
    case W_VOLBAR: slider(x, y, w, h, (int32_t)master_vol * 10, C_BLU); break;
    case W_PULSE:
      for (int32_t i = 0; i < (int32_t)click_beats; i++)
      {
        int32_t  bw  = w / (int32_t)click_beats;
        int32_t  hot = (beat_idx >= 0 && (beat_idx % (int32_t)click_beats) == i) ? 1 : 0;
        uint32_t c   = (hot != 0) ? col_mix((i == 0) ? C_ACC : C_BLU, C_WHT, pulse() * 16) : C_WELL;
        rr(x + i * bw + 4, y, bw - 8, h, 12, c, c);
      }
      break;
    case W_CLK0:
    case W_CLK1:
    case W_CLK2:
    case W_CLK3:
      ibutton(x, y, w, h, (click_type == (uint32_t)(k - W_CLK0)) ? C_BLU : C_BTN, down, I_NONE, 0U,
              (k == W_CLK0) ? "KL~PS" : (k == W_CLK1) ? "PUU" : (k == W_CLK2) ? "KELL" : "PIIKS", &Font24, C_TXT);
      break;
    case W_CVOL:
      text(x, y + 10, &Font16, "KLIKI HELI", C_MUT);
      text(x, y + 32, &Font24, fmt_u("", click_vol), C_TXT);
      break;
    case W_CVOLBAR: slider(x, y, w, h, (int32_t)click_vol * 10, C_BLU); break;
    case W_TIMELINE: draw_timeline(x, y, w, h); break;
    case W_GRID:     draw_grid(x, y, w, h); break;
    case W_STOP:
    case W_STOP2:
    case W_STOP3:
      on = (loop_state != LOOP_OFF || grv_state != GRV_OFF) ? 1 : 0;
      ibutton(x, y, w, h, (on != 0) ? C_RED : C_BTN, down, I_STOP, (on != 0) ? C_TXT : C_MUT, "STOPP",
              (k == W_STOP) ? &Font16 : &Font24, (on != 0) ? C_TXT : C_MUT);
      break;
    case W_DEMO:  ibutton(x, y, w, h, (grv_state == GRV_DEMO) ? C_BLU : C_BTN, down, I_PLAY, C_TXT, "KUULA", &Font24, C_TXT); break;
    case W_PRACT: ibutton(x, y, w, h, (grv_state == GRV_PLAY) ? C_BLU : C_GRN, down, I_PLAY, C_TXT, "M{NGI KAASA", &Font24, C_TXT); break;
    case W_BAND:  ibutton(x, y, w, h, (band_on != 0) ? C_GRN : C_BTN, down, (band_on != 0) ? I_ON : I_OFF, C_TXT, "B{ND", &Font24, C_TXT); break;
    case W_BPMVAL:
      rr(x, y, w, h - 4, 9, C_WELL, C_WELL);
      ctext(x, y + 17, w, &Font24, fmt_u("", click_bpm), C_ACC);
      ctext(x, y + 50, w, &Font16, "BPM", C_MUT);
      break;
    case W_SCORE:
    {
      int32_t  sc = grv_score();
      uint32_t c  = (sc >= 80) ? 0xFF5FE08FU : (sc >= 50) ? COL_HOT : C_TXT;
      rr(x, y, w, h - 4, 9, C_WELL, C_WELL);
      if (sc_perfect + sc_good + sc_miss + sc_extra == 0) { ctext(x, y + 32, w, &Font20, "TULEMUS", C_MUT); break; }
      ctext(x, y + 14, w, &Font24, fmt_u("TULEMUS ", (uint32_t)sc), c);
      text(x + 16, y + 50, &Font16, fmt_u("TABAS ", (uint32_t)(sc_perfect + sc_good)), C_MUT);
      text(x + 122, y + 50, &Font16, fmt_u("M||DA ", (uint32_t)sc_miss), C_MUT);
      break;
    }
    case W_BARS1:
    case W_BARS2:
    case W_BARS4:
      on = (k == W_BARS1) ? 1 : (k == W_BARS2) ? 2 : 4;
      ibutton(x, y, w, h, (loop_bars == on) ? C_BLU : C_BTN, down, I_NONE, 0U, fmt_u("", (uint32_t)on), &Font24, C_TXT);
      break;
    case W_CLEAR:
      ibutton(x, y, w, h, C_BTN, down, I_NONE, 0U, "KUSTUTA", &Font24, (loop_n != 0) ? C_TXT : C_MUT);
      break;
    case W_VU:
      for (int32_t i = 0; i < 24; i++)
      {
        uint32_t c = (i < 15) ? C_GRN : (i < 20) ? C_ACC : C_RED;
        rr(x + (i * w) / 24, y + 2, w / 24 - 3, h - 4, 3, (i < vu_level) ? c : C_WELL, (i < vu_level) ? c : C_WELL);
      }
      break;
    case W_DIAG:
      text(x, y,       &Font16, fmt_diag(0), C_MUT);
      text(x, y + 26,  &Font16, fmt_diag(1), C_MUT);
      text(x + 380, y + 26, &Font16, fmt_diag(2), C_MUT);
      break;
    default: break;
  }
}

static const char *page_title(void)
{
  return (ui_page == PG_LOOPER) ? "LOOPER" : (ui_page == PG_TEMPO) ? "METRONOOM" : (ui_page == PG_LESSONS) ? "TUNNID" :
         (ui_page == PG_PRACTICE) ? grooves[grv_sel].name : (ui_page == PG_KITS) ? "KOMPLEKTID" : "HELI";
}

/* The unchanging part of a page. */
static void ui_scene(void)
{
  set_clip(0, 0, 800, 480);
  for (int32_t y = 78; y < 480; y++) hspan(0, 800, y, col_mix(C_BG0, C_BG1, ((y - 78) * 256) / 402));
  for (int32_t y = 0; y < 78; y++) hspan(0, 800, y, col_mix(0xFF262D3BU, 0xFF171B25U, (y * 256) / 78));
  box(0, 77, 800, 1, C_EDGE);

  if (ui_page == PG_DRUMS)
  {
    box(0, 77, 800, 41, 0xFF171B25U);
    set_clip(0, 118, 800, 362);
    scene_kit();
    return;
  }
  if (ui_page == PG_HOME) { text(24, 28, &Font24, "TRUMMIMOODUL", C_TXT); return; }

  text(174, 28, &Font24, page_title(), C_TXT);
  if (ui_page == PG_LOOPER)
  {
    card(8, 84, 784, 148, "SALVESTUS");
    ctext(8, 406, 96, &Font20, "TAKTE", C_MUT);
  }
  else if (ui_page == PG_PRACTICE) card(8, 84, 784, 202, "");
  else if (ui_page == PG_SOUND)
  {
    card(8, 84, 784, 128, "HELITUGEVUS");
    card(8, 222, 390, 140, (in_present != 0) ? "MUUSIKA SISEND" : "MUUSIKA SISEND PUUDUB");
    card(408, 222, 384, 140, "EKRAANI HELEDUS");
    card(8, 372, 784, 100, "OLEK");
  }
}

/* ---- ui drawing: end ---- */

/* ---- compositor ---- */

/* main() maps all of SDRAM write-through, which makes every pixel drawn a bus
   access. Only the DMA2D reads the canvas behind the CPU's back, and blit()
   cleans for it, so these 4 MB can be write-back. */
static void canvas_cache_init(void)
{
  MPU_Region_InitTypeDef m = {0};
  SCB_CleanInvalidateDCache();
  HAL_MPU_Disable();
  m.Enable           = MPU_REGION_ENABLE;
  m.BaseAddress      = 0xD0400000U;
  m.Size             = MPU_REGION_SIZE_4MB;
  m.AccessPermission = MPU_REGION_FULL_ACCESS;
  m.TypeExtField     = MPU_TEX_LEVEL1;
  m.IsCacheable      = MPU_ACCESS_CACHEABLE;
  m.IsBufferable     = MPU_ACCESS_BUFFERABLE;
  m.IsShareable      = MPU_ACCESS_NOT_SHAREABLE;
  m.DisableExec      = MPU_INSTRUCTION_ACCESS_DISABLE;
  m.Number           = MPU_REGION_NUMBER3;
  HAL_MPU_ConfigRegion(&m);
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
}

/* Copy part of the canvas to the visible frame buffer. */
static void blit(int32_t sx, int32_t sy, int32_t dx, int32_t dy, int32_t w, int32_t h)
{
  if (w <= 0 || h <= 0) return;
  for (int32_t j = sy; j < sy + h; j++)     /* the canvas is write-back cached */
  {
    uint32_t a0 = (uint32_t)&cv[j * 800 + sx] & ~31U;
    uint32_t a1 = (uint32_t)&cv[j * 800 + sx + w];
    SCB_CleanDCache_by_Addr((uint32_t *)a0, (int32_t)(a1 - a0));
  }
  while (DMA2D->CR & DMA2D_CR_START) { }
  DMA2D->CR      = 0U;                      /* memory to memory, no conversion */
  DMA2D->IFCR    = 0x3FU;
  DMA2D->FGMAR   = (uint32_t)&cv[sy * 800 + sx];
  DMA2D->FGOR    = (uint32_t)(800 - w);
  DMA2D->FGPFCCR = 0U;                      /* ARGB8888 */
  DMA2D->OMAR    = LCD_LAYER_0_ADDRESS + (uint32_t)(dy * 800 + dx) * 4U;
  DMA2D->OOR     = (uint32_t)(800 - w);
  DMA2D->OPFCCR  = 0U;
  DMA2D->NLR     = ((uint32_t)w << 16) | (uint32_t)h;
  DMA2D->CR      = DMA2D_CR_START;
  while (DMA2D->CR & DMA2D_CR_START) { }
}

static int32_t pad_cue[NUM_GRID];               /* cue level on screen */
static int32_t wid_drawn[NUM_WID];
static int32_t wid_next[NUM_WID];

/* Put the background back under a rectangle and clip drawing to it. */
static void ui_begin(int32_t x, int32_t y, int32_t w, int32_t h)
{
  set_clip(x, y, w, h);
  for (int32_t j = y; j < y + h; j++)
    memcpy(&cv[j * 800 + x], &scene[j * 800 + x], (size_t)w * 4U);
}

static void ui_refresh(int32_t k, uint8_t show)
{
  const int32_t *r = &wid[k * 5 + 1];
  wid_drawn[k] = ui_state(k);
  wid_next[k]  = ui_now + 25;
  ui_begin(r[0], r[1], r[2], r[3]);
  ui_draw(k);
  if (show) blit(r[0], r[1], r[0], r[1], r[2], r[3]);
}

static void pad_refresh(int32_t i, uint8_t show)
{
  int32_t at  = (int32_t)pads[i].hit_at;
  int32_t vel = pads[i].hit_vel;
  int32_t t   = ui_now - at;
  int32_t m   = is_cymbal(i) ? 14 : 0;              /* room to swing */
  int32_t x   = kit_cx[i] - kit_rx[i] - 1, w = 2 * kit_rx[i] + 3;
  int32_t y   = kit_cy[i] - kit_ry[i] - m - 1, h = 2 * (kit_ry[i] + m) + 3;

  if (t < 0) t = 0;                                 /* hit after ui_now was read */
  if (t >= (is_cymbal(i) ? ANIM_CYMBAL_MS : ANIM_DRUM_MS)) vel = 0;
  pad_cue[i]         = grv_cue(i);
  pads[i].drawn_hot  = vel ? 1U : 0U;
  pads[i].drawn_at   = (uint32_t)at;
  pads[i].drawn_tick = ui_now;
  ui_begin(x, y, w, h);
  draw_surface(i, t, vel, pad_cue[i]);
  if (show) blit(x, y, x, y, w, h);
}

/* Compose a page off screen, then slide it in over the old one. */
static void ui_open(int32_t page)
{
  static const int32_t steps[9] = { 170, 330, 470, 580, 665, 725, 765, 790, 800 };
  int32_t from_right = (page >= ui_page);

  ui_page = page;
  ui_scene();
  memcpy(scene, cv, 800U * 480U * 4U);
  if (page == PG_DRUMS) for (int32_t i = 0; i < (int32_t)NUM_GRID; i++) pad_refresh(i, 0U);
  for (int32_t k = 0; k < NUM_WID; k++) if (on_page(k)) ui_refresh(k, 0U);

  for (uint32_t s = 0; s < 9U; s++)
  {
    uint32_t t0 = HAL_GetTick();
    int32_t  w  = steps[s];
    if (from_right) blit(0, 0, 800 - w, 0, w, 480);
    else            blit(800 - w, 0, 0, 0, w, 480);
    while ((HAL_GetTick() - t0) < 16U) { }
  }
}

/* Where the beat is: loop position when one is running, else the metronome. */
static void ui_beat(void)
{
  int32_t beat;

  if (grv_state != GRV_OFF)
  {
    int32_t bar = grv_bar(), t = grv_t;
    beat_total = 4;
    beat = ((((t < 0) ? t + bar : t) % bar) * 4) / bar;
  }
  else if (loop_len && loop_state != LOOP_OFF)
  {
    beat_total = (int32_t)(click_beats * loop_bars);
    beat = (int32_t)((loop_pos * (uint32_t)beat_total) / loop_len);
  }
  else
  {
    beat_total = (int32_t)click_beats;
    /* click_beat has already advanced past the click that just fired */
    beat = click_on ? (int32_t)((click_beat + click_beats - 1U) % click_beats) : -1;
  }
  if (beat != beat_idx) { beat_idx = beat; beat_tick = ui_now; }
}

/* Draws at most one thing per call, so touch is polled between every two.
   A struck instrument goes first, then whatever has changed, round robin. */
static void ui_tick(void)
{
  static int32_t next;
  static int32_t vu_at;

  ui_beat();
  if (ui_now - vu_at >= 30)
  {
    int32_t pk = out_peak / 1365;                   /* 32767 -> 24 bars */
    out_peak = 0; vu_at = ui_now;
    if (pk > 24) pk = 24;
    vu_level = (pk >= vu_level) ? pk : vu_level - 1;
  }

  if (ui_page == PG_DRUMS)
    for (int32_t i = 0; i < (int32_t)NUM_GRID; i++)
      if (pads[i].hit_vel && pads[i].hit_at != pads[i].drawn_at) { pad_refresh(i, 1U); return; }

  for (int32_t n = 0; n < NUM_WID + (int32_t)NUM_GRID; n++)
  {
    next = (next + 1) % (NUM_WID + (int32_t)NUM_GRID);
    if (next < NUM_WID)
    {
      if (on_page(next) && ui_now >= wid_next[next] && ui_state(next) != wid_drawn[next])
      { ui_refresh(next, 1U); return; }
    }
    else if (ui_page == PG_DRUMS)
    {
      int32_t i = next - NUM_WID;
      if ((pads[i].drawn_hot || grv_cue(i) != pad_cue[i]) && ui_now - pads[i].drawn_tick >= 20) { pad_refresh(i, 1U); return; }
    }
  }
}

/* Nearest widget within 8 px, so the gaps between buttons are not dead. On
   the drums page nothing reaches down into the kit. */
static int32_t ui_hit(int32_t tx, int32_t ty)
{
  int32_t best = 9, hit = -1;

  if (ui_page == PG_DRUMS && ty >= 118) return -1;
  for (int32_t k = 0; k < NUM_WID; k++)
  {
    if (!on_page(k)) continue;
    int32_t x = wid[k * 5 + 1], y = wid[k * 5 + 2];
    int32_t dx = (tx < x) ? x - tx : tx - (x + wid[k * 5 + 3] - 1);
    int32_t dy = (ty < y) ? y - ty : ty - (y + wid[k * 5 + 4] - 1);
    if (dx < 0) dx = 0;
    if (dy < 0) dy = 0;
    if (dy > dx) dx = dy;
    if (dx < best) { best = dx; hit = k; }
  }
  return hit;
}

#pragma GCC pop_options

/* ---------------------------------------------------------------------------*/
/* Actions. These only change state; ui_tick notices and redraws.              */
/* ---------------------------------------------------------------------------*/

static void DrumPad_SetKit(uint32_t k)
{
  if (k == kit_index) return;
  kit_index = k;
  DrumPad_BuildKit(kit_index);
}

static void DrumPad_KitStep(int32_t dir)
{
  DrumPad_SetKit((kit_index + (dir > 0 ? 1U : NUM_KITS - 1U)) % NUM_KITS);
}

static void DrumPad_SetVol(int32_t v)
{
  if (v < 0)   v = 0;
  if (v > 100) v = 100;
  if ((uint32_t)v == master_vol) return;
  master_vol = (uint32_t)v;
  BSP_AUDIO_OUT_SetVolume(0, master_vol);
}

/* Everything running is rescaled together, so the click, the loop and the
   lesson stay in step through a tempo change. */
static void DrumPad_SetBpm(int32_t v)
{
  uint32_t old = click_bpm;
  if (v < 40)  v = 40;
  if (v > 240) v = 240;
  if ((uint32_t)v == old) return;

  uint32_t pm = __get_PRIMASK();
  __disable_irq();
  int32_t bar = grv_bar();
  click_bpm  = (uint32_t)v;
  click_next = (click_next * old) / (uint32_t)v;
  grv_t      = (int32_t)(((int64_t)grv_t * grv_bar()) / bar);
  loop_pos   = (uint32_t)(((uint64_t)loop_pos * old) / (uint32_t)v);
  Loop_Retime();
  __set_PRIMASK(pm);
}

/* Silences the loop or lesson; what was recorded is kept. A click that was
   only switched on for them goes off again. */
static void Transport_Stop(void)
{
  uint32_t pm = __get_PRIMASK();
  __disable_irq();
  loop_state = LOOP_OFF; loop_pos = 0U;
  grv_state  = GRV_OFF;
  bass_env = 0.0f; chord_env = 0.0f;
  if (click_auto) { click_on = 0U; click_auto = 0U; }
  __set_PRIMASK(pm);
}

/* Swaps the metronome sound, and lets it be heard when nothing is running. */
static void Click_Sound(uint32_t type)
{
  uint32_t pm = __get_PRIMASK();
  __disable_irq();
  for (uint32_t i = 0; i < DRUM_VOICES; i++)
    if (voices[i].data == click_hi || voices[i].data == click_lo) voices[i].active = 0U;
  __set_PRIMASK(pm);

  click_type = type;
  gen_click(click_hi, CLICKHI_LEN, type, 1U);
  gen_click(click_lo, CLICKLO_LEN, type, 0U);
  if (!click_on) voice_start(click_hi, CLICKHI_LEN, (256 * (int32_t)click_vol) / 70, 0U, NO_PAD);
}

/* Starts the click on beat one together with whatever is about to run. */
static void Transport_Click(void)
{
  if (!click_on) { click_on = 1U; click_auto = 1U; }
  click_restart = 1U;
}

static void DrumPad_ClickToggle(void)
{
  click_on   = click_on ? 0U : 1U;
  click_auto = 0U;
  if (click_on && loop_state == LOOP_OFF && grv_state == GRV_OFF) click_restart = 1U;
}

static void DrumPad_LoopButton(void)
{
  switch (loop_state)
  {
    case LOOP_OFF:
    {
      Transport_Stop();                            /* a lesson may be running */
      uint32_t pm = __get_PRIMASK();
      __disable_irq();
      loop_len = Loop_Length();
      loop_pos = 0U;
      Transport_Click();
      loop_state = loop_n ? LOOP_PLAY : LOOP_REC;
      __set_PRIMASK(pm);
      break;
    }
    case LOOP_REC:  loop_state = LOOP_PLAY; break;
    case LOOP_PLAY: loop_state = LOOP_ARM;  break; /* overdub next pass */
    default:        loop_state = LOOP_PLAY; break; /* cancel overdub */
  }
}

static void Groove_Start(int32_t mode)
{
  Transport_Stop();
  uint32_t pm = __get_PRIMASK();
  __disable_irq();
  grv_t = -grv_bar();                              /* one bar of count-in */
  grv_n = 0; grv_f = 0;
  for (int32_t i = 0; i < 32; i++) grv_got[i] = 0;
  sc_perfect = 0; sc_good = 0; sc_miss = 0; sc_extra = 0; judge = J_NONE;
  Transport_Click();
  grv_state = mode;
  __set_PRIMASK(pm);
}

static void Groove_Select(int32_t i)
{
  int32_t mode = grv_state;
  if (mode != GRV_OFF) Transport_Stop();
  grv_sel = i;
  DrumPad_SetBpm(grooves[i].bpm);
  if (mode != GRV_OFF) Groove_Start(mode);
}

/* Standby: dark and silent until the screen is touched or the joystick is
   pressed. The board has no way to cut its own supply. Settings and the
   recorded loop survive. */
static void DrumPad_Standby(void)
{
  uint32_t tx, ty;

  Transport_Stop();
  engine_mute = 1U;
  BSP_AUDIO_OUT_SetVolume(0, 0);
  set_clip(0, 0, 800, 480);
  for (int32_t h = 24; h <= 240; h += 24)          /* close like an old TV */
  {
    box(0, 0, 800, h, C_BLK);
    box(0, 480 - h, 800, h, C_BLK);
    if (h < 240) { box(0, h, 800, 2, 0xFF6F86B0U); box(0, 478 - h, 800, 2, 0xFF6F86B0U); }
    blit(0, 0, 0, 0, 800, 480);
    HAL_Delay(12);
  }
  (void)BSP_LCD_SetBrightness(0, 0);
  (void)BSP_LCD_DisplayOff(0);

  tc_down = 1U; tc_pend = 0U; tc_down_since = HAL_GetTick();   /* lift first */
  JoyPinPressed = 0;
  while (!touch_press(&tx, &ty) && !JoyPinPressed) HAL_Delay(15);
  JoyPinPressed = 0;

  ui_now = (int32_t)HAL_GetTick();
  pwr_hold = 0; press_id = -1; ui_drag = -1;
  ui_open(PG_DRUMS);
  (void)BSP_LCD_DisplayOn(0);
  (void)BSP_LCD_SetBrightness(0, lcd_levels[lcd_level]);
  BSP_AUDIO_OUT_SetVolume(0, master_vol);
  engine_mute = 0U;
}

static void ui_slide(int32_t k, int32_t tx)
{
  int32_t span = wid[k * 5 + 3] - 2 * SLIDER_PAD;
  int32_t p    = tx - wid[k * 5 + 1] - SLIDER_PAD;
  if (p < 0)    p = 0;
  if (p > span) p = span;
  if (k == W_VOLBAR) DrumPad_SetVol((p * 100 + span / 2) / span);
  else if (k == W_CVOLBAR) click_vol = (uint32_t)((p * 100 + span / 2) / span);
  else               DrumPad_SetBpm(40 + (p * 200 + span / 2) / span);
}

static void ui_action(int32_t k, int32_t tx)
{
  press_id    = k;
  press_until = ui_now + 110;

  if (k >= W_GO0 && k <= W_GO5)
  {
    static const uint8_t go[6] = { PG_DRUMS, PG_LESSONS, PG_LOOPER, PG_TEMPO, PG_KITS, PG_SOUND };
    ui_open(go[k - W_GO0]);
    return;
  }
  if (k >= W_GRV0 && k <= W_GRVLAST) { Groove_Select(k - W_GRV0); ui_open(PG_PRACTICE); return; }
  if (k >= W_KIT0 && k <= W_KITLAST) { DrumPad_SetKit((uint32_t)(k - W_KIT0)); return; }
  if (k >= W_MUS0 && k <= W_MUS3)    { if (in_present) music_level = (uint8_t)(k - W_MUS0); return; }
  if (k >= W_LCD0 && k <= W_LCD3)
  {
    lcd_level = (uint8_t)(k - W_LCD0);
    (void)BSP_LCD_SetBrightness(0, lcd_levels[lcd_level]);
    return;
  }

  switch (k)
  {
    case W_HOME:    ui_open(PG_HOME);                     break;
    case W_MENU:    ui_open((ui_page == PG_PRACTICE) ? PG_LESSONS : PG_HOME); break;
    case W_INFO:    if (ui_page != PG_TEMPO) ui_open(PG_TEMPO); break;
    case W_POWER:   pwr_since = ui_now; pwr_tip = ui_now + 1500; break;
    case W_STOP:
    case W_STOP2:
    case W_STOP3:   Transport_Stop();                     break;
    case W_DEMO:    Groove_Start(GRV_DEMO);               break;
    case W_PRACT:   Groove_Start(GRV_PLAY); ui_open(PG_DRUMS); break;
    case W_BAND:    band_on = band_on ? 0 : 1;            break;
    case W_KITNAME: ui_open(grv_state != GRV_OFF ? PG_PRACTICE : PG_KITS); break;
    case W_CLICK:
    case W_CLICK2:
    case W_CLICK3:  DrumPad_ClickToggle();                break;
    case W_LOOP:
    case W_LOOP2:   DrumPad_LoopButton();                 break;
    case W_VOLDN:
    case W_VOLDN2:  DrumPad_SetVol((int32_t)master_vol - 5); break;
    case W_VOLUP:
    case W_VOLUP2:  DrumPad_SetVol((int32_t)master_vol + 5); break;
    case W_BPMDN:
    case W_BPMDN2:  DrumPad_SetBpm((int32_t)click_bpm - 1);  break;
    case W_BPMUP:
    case W_BPMUP2:  DrumPad_SetBpm((int32_t)click_bpm + 1);  break;
    case W_CLK0:
    case W_CLK1:
    case W_CLK2:
    case W_CLK3:    Click_Sound((uint32_t)(k - W_CLK0));  break;
    case W_CVOLBAR:
    case W_BPMBAR:
    case W_VOLBAR:  ui_drag = k; ui_slide(k, tx);         break;
    case W_BARS1:   loop_bars = 1U; Loop_Retime();        break;
    case W_BARS2:   loop_bars = 2U; Loop_Retime();        break;
    case W_BARS4:   loop_bars = 4U; Loop_Retime();        break;
    case W_CLEAR:   if (loop_state != LOOP_OFF) Transport_Stop(); Loop_Clear(); break;
    default:        break;
  }
}

/* BSP_AUDIO_IN_Init quietly switches both directions to four slots per frame.
   Fed stereo, that plays everything at 96 kHz: an octave up and at twice the
   tempo. Headphones and line in live on slots 0 and 2. */
static void sai_two_slots(SAI_HandleTypeDef *h)
{
  if (h->Instance == NULL) return;
  __HAL_SAI_DISABLE(h);
  h->SlotInit.SlotActive = CODEC_AUDIOFRAME_SLOT_02;
  (void)HAL_SAI_Init(h);
  __HAL_SAI_ENABLE(h);
}

/* ---------------------------------------------------------------------------*/
/* Entry point - called from main(), never returns                             */
/* ---------------------------------------------------------------------------*/

void DrumPad_demo(void)
{
  BSP_AUDIO_Init_t ainit;
  TS_Init_t        tsinit;
  uint32_t         x_size, y_size;
  uint32_t         joy_block_until = 0U;

  BSP_LCD_GetXSize(0, &x_size);
  BSP_LCD_GetYSize(0, &y_size);

  UTIL_LCD_Clear(UTIL_LCD_COLOR_BLACK);
  UTIL_LCD_SetFont(&Font20);
  UTIL_LCD_SetBackColor(UTIL_LCD_COLOR_BLACK);
  UTIL_LCD_SetTextColor(UTIL_LCD_COLOR_WHITE);
  UTIL_LCD_DisplayStringAt(0, y_size / 2U, (uint8_t *)"LAEN...", CENTER_MODE);

  memset((void *)voices, 0, sizeof(voices));
  memset(audio_buf, 0, sizeof(audio_buf));
  MidiMap_Init();
  DrumPad_BuildKit(kit_index);

  tsinit.Width       = x_size;
  tsinit.Height      = y_size;
  tsinit.Orientation = TS_SWAP_XY | TS_SWAP_Y;
  tsinit.Accuracy    = 0;      /* raw: repeat reads must stay distinguishable */
  ts_cfg = tsinit;                       /* the watchdog re-inits with this */
  if (BSP_TS_Init(0, &tsinit) != BSP_ERROR_NONE)
  {
    UTIL_LCD_SetTextColor(UTIL_LCD_COLOR_RED);
    UTIL_LCD_DisplayStringAt(0, y_size / 2U, (uint8_t *)"PUUTEEKRAANI VIGA", CENTER_MODE);
    while (1) { }
  }

  ainit.Device        = AUDIO_OUT_DEVICE_HEADPHONE;
  ainit.ChannelsNbr   = 2;
  ainit.SampleRate    = DRUM_SR;
  ainit.BitsPerSample = AUDIO_RESOLUTION_16B;
  ainit.Volume        = master_vol;
  if (BSP_AUDIO_OUT_Init(0, &ainit) != BSP_ERROR_NONE)
  {
    UTIL_LCD_SetTextColor(UTIL_LCD_COLOR_RED);
    UTIL_LCD_DisplayStringAt(0, y_size / 2U, (uint8_t *)"HELIKIIBI VIGA", CENTER_MODE);
    while (1) { }
  }

  /* Line in on CN10 for play-along. Optional: if the codec refuses it the
     drums still work and the MUSIC button reads NO IN. */
  {
    BSP_AUDIO_Init_t iinit;
    iinit.Device        = AUDIO_IN_DEVICE_ANALOG_MIC;
    iinit.ChannelsNbr   = 2;
    iinit.SampleRate    = DRUM_SR;
    iinit.BitsPerSample = AUDIO_RESOLUTION_16B;
    iinit.Volume        = 80;
    memset(in_buf, 0, sizeof(in_buf));
    if (BSP_AUDIO_IN_Init(0, &iinit) == BSP_ERROR_NONE) in_present = 1U;
    sai_two_slots(&haudio_in_sai);
    sai_two_slots(&haudio_out_sai);
    BSP_AUDIO_OUT_SetDevice(0, AUDIO_OUT_DEVICE_HEADPHONE);
  }

  (void)BSP_LCD_SetBrightness(0, lcd_levels[lcd_level]);
  ui_now = (int32_t)HAL_GetTick();
  canvas_cache_init();
  ui_open(PG_DRUMS);

  MidiIn_Init();
  AudioInHalfHook = in_half;
  AudioInFullHook = in_full;
  if (in_present) BSP_AUDIO_IN_Record(0, (uint8_t *)in_buf, sizeof(in_buf));
  AudioOutHook = DrumPad_FillHalf;
  SCB_CleanDCache_by_Addr((uint32_t *)audio_buf, sizeof(audio_buf));
  BSP_AUDIO_OUT_Play(0, (uint8_t *)audio_buf, DRUM_BUF_BYTES);
  BSP_AUDIO_OUT_SetVolume(0, master_vol);
  BSP_JOY_Init(JOY1, JOY_MODE_EXTI, JOY_ALL);
  JoyPinPressed = 0;

  while (1)
  {
    uint32_t now = HAL_GetTick();
    uint32_t tx, ty;
    ui_now = (int32_t)now;

    /* ---- touch ---- */
    if (touch_press(&tx, &ty))
    {
      int32_t k = ui_hit((int32_t)tx, (int32_t)ty);
      int32_t p = (k < 0 && ui_page == PG_DRUMS) ? DrumPad_HitTest((int32_t)tx, (int32_t)ty) : -1;

      if (k >= 0) ui_action(k, (int32_t)tx);
      else if (p >= 0 && now >= pads[p].lock_until)
      {
        /* top edge loudest, bottom edge softest */
        int32_t dy  = (int32_t)ty - (kit_cy[p] - kit_ry[p]);
        int32_t vel = 127 - (dy * 100) / (2 * kit_ry[p] + kit_dp[p]);
        if (vel > 127) vel = 127;
        if (vel <  20) vel =  20;
        pads[p].lock_until = now + TOUCH_LOCK_MS;
        trig_src = 'T';
        DrumPad_Trigger((uint32_t)p, (uint8_t)vel);
      }
    }
    else if (ui_drag >= 0)
    {
      int32_t dy = (int32_t)tc_cy - (wid[ui_drag * 5 + 2] + wid[ui_drag * 5 + 4] / 2);
      if (!tc_down) ui_drag = -1;
      else if (dy > -90 && dy < 90) ui_slide(ui_drag, (int32_t)tc_cx);  /* else a stray read */
    }

    /* ---- power key: hold to switch off ---- */
    if (press_id == W_POWER && pwr_since)
    {
      if (!tc_down) { pwr_since = 0; pwr_hold = 0; }
      else
      {
        pwr_hold = (ui_now - pwr_since) / 50;
        if (pwr_hold >= 16) { pwr_since = 0; DrumPad_Standby(); continue; }
      }
    }

    /* ---- joystick, debounced: the EXTI is rising-edge only, so one press
            of a bouncing contact arrives as several interrupts ---- */
    uint32_t joy = JoyPinPressed;
    JoyPinPressed = 0;
    if (joy && now >= joy_block_until)
    {
      joy_block_until = now + JOY_DEBOUNCE_MS;
      switch (joy)
      {
        case JOY_UP:    DrumPad_SetVol((int32_t)master_vol + 5); break;
        case JOY_DOWN:  DrumPad_SetVol((int32_t)master_vol - 5); break;
        case JOY_RIGHT: DrumPad_KitStep(1);    break;
        case JOY_LEFT:  DrumPad_KitStep(-1);   break;
        case JOY_SEL:   DrumPad_ClickToggle(); break;
        default:        break;
      }
    }

    ui_tick();
  }
}
