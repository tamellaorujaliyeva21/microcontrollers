/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
#define FRAME_START        0xA5
#define MSG_READING        0x01     /* STM32 -> board A */
#define MSG_REPORT         0x02     /* board B -> STM32 */
#define MSG_SET_INTERVAL   0x03     /* STM32 -> board B (-> board A over the air) */
#define MSG_INTERVAL_ECHO  0x04     /* board B -> STM32: board A reported the interval back */
#define MSG_ACK            0x05     /* STM32 -> B, and A -> STM32 */
#define MSG_RESEND         0x06     /* STM32 -> board A */
#define FRAME_MAX_PAYLOAD  32

typedef struct __attribute__((packed)) {   /* 16 bytes, same as board A */
    float    temp_c;
    float    rh_pct;
    float    soil_pct;
    uint16_t batt_mv;
    uint16_t seq;                          /* 16 bits now: wraps from 65535 to 0 */
} reading_t;

typedef struct __attribute__((packed)) {   /* 11 bytes, same as board B */
    uint16_t seq;
    int16_t  temp_x100;
    uint16_t rh_x100;
    uint16_t soil_x10;
    uint16_t batt_mv;
    int8_t   rssi;
} report_t;

typedef struct {
    uint8_t state, len, type, idx;
    uint8_t buf[FRAME_MAX_PAYLOAD];
} parser_t;

typedef struct {
    report_t r;
    uint32_t t_rx;                          /* TIM2 count when the frame ended */
} rx_item_t;

typedef struct {                            /* one slot of the catch-up buffer */
    reading_t r;
    uint32_t  t_ms;                         /* when it was last (re)sent */
} entry_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define N_READINGS       180u     /* Lab 7b: 20 trials per setting. Lab 7c: use e.g. 120 (max 256) */
#define SEND_PERIOD_MS   1000u   /* Lab 7c: 1000u is a good rate for the tin test */
#define START_DELAY_MS   2000u   /* let the ESP32 boards boot and connect */
#define RXQ_LEN          16u
#define SEQ_START        0u      /* try 65530u to watch the sequence number wrap */
#define NBUF             64u     /* must divide 65536 (Act 9 oral) */
#define ACK_PERIOD_MS    500u   /* how often the STM32 says what it has */
#define RESEND_GRACE_MS  1500u   /* do not resend what is probably still in flight */
#define SUMMARY_WAIT_MS  8000u   /* Lab 7c: use 8000u so late resends can still arrive */
#define RESEND_GAP_MS    60u     /* pause between two resends: 2 connection intervals at 30 ms */
#define LATE_US          (RESEND_GRACE_MS * 1000u)  /* dt above this = a catch-up reading, not a live one */
#define CATCHUP_ENABLE   1u      /* Point 2: 0 = no catch-up, lost readings stay lost. Point 3: 1 = catch-up ON */
#define RT_TEST          0u      /* 1 = after the latency run, time the reverse path */
#define RT_TRIALS        20u
#define RT_PERIOD_MS     2000u
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart6;

/* USER CODE BEGIN PV */
static parser_t  p6, p1;                    /* parsers for USART6 (from B) and USART1 (from A) */
static uint8_t   rx6_byte, rx1_byte;        /* one-byte interrupt receive */
static rx_item_t rxq[RXQ_LEN];
static volatile uint8_t q_head, q_tail;
static volatile uint32_t rx6_bytes, rx6_frames, rx6_errs;   /* debug counters */
static uint16_t  exp_seq = SEQ_START;

/* set in the interrupts, used in the main loop */
static volatile uint8_t  ack_flag;          /* an ack came over the air via board A */
static volatile uint16_t ack_upto_rx;
static volatile uint8_t  echo_flag;         /* board A reported the interval back */
static volatile uint16_t echo_val;
static volatile uint32_t echo_t;

static uint32_t  t_sent[256];               /* TIM2 count when each reading was handed to board A */
static uint8_t   seen[256];                 /* both indexed by k = seq - SEQ_START */
static uint32_t  latency[N_READINGS];       /* microseconds */
static uint16_t  n_sent, n_recv;
static uint32_t  last_send_ms;
static uint8_t   summary_done;

/* catch-up buffer (Lecture 8, Act 9) */
static entry_t   buf[NBUF];
static uint16_t  next_seq = SEQ_START;
static uint16_t  rx_upto  = (uint16_t)(SEQ_START - 1u);   /* highest seq received with no gaps before it */
static uint8_t   got[256];                                 /* arrived out of order, waiting for a gap to fill */
static uint32_t  last_ack_ms;
static uint16_t  rs_next;                                  /* resend cursor */
static uint8_t   rs_active;
static uint32_t  rs_last_ms;
static uint16_t  n_resent, n_late, n_lat;                  /* resends sent / late arrivals / live latencies */
static uint32_t  late_max;                                 /* longest delay of a catch-up reading, us */
/* reverse path test */
static uint16_t  rt_sent, rt_got;
static uint32_t  rt_t0[RT_TRIALS], rt_dt[RT_TRIALS], rt_last_ms;
static uint8_t   rt_ok[RT_TRIALS], rt_done;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART6_UART_Init(void);
/* USER CODE BEGIN PFP */
static uint8_t crc8(const uint8_t *d, size_t n);
static void    frame_send(UART_HandleTypeDef *h, uint8_t type, const void *payload, uint8_t len);
static uint8_t parser_feed(parser_t *p, uint8_t b);
static void    console(const char *fmt, ...);
static void    sort_u32(uint32_t *a, uint16_t n);
/* USER CODE END PFP */
static void print_stats(const char *label, uint32_t *a, uint16_t n);

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static uint8_t crc8(const uint8_t *d, size_t n)
{
    uint8_t c = 0;
    while (n--) {
        c ^= *d++;
        for (int i = 0; i < 8; i++)
            c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1);
    }
    return c;
}

static void frame_send(UART_HandleTypeDef *h, uint8_t type, const void *payload, uint8_t len)
{
    uint8_t f[FRAME_MAX_PAYLOAD + 4];
    f[0] = FRAME_START;
    f[1] = len;
    f[2] = type;
    memcpy(&f[3], payload, len);
    f[3 + len] = crc8(&f[1], (size_t)len + 2);
    HAL_UART_Transmit(h, f, (uint16_t)(len + 4), 100);
}

/* returns 1 when a complete frame with a good CRC has been received */
static uint8_t parser_feed(parser_t *p, uint8_t b)
{
    switch (p->state) {
    case 0:                                   /* wait for start byte */
        if (b == FRAME_START) p->state = 1;
        break;
    case 1:                                   /* length */
        if (b > FRAME_MAX_PAYLOAD) p->state = 0;
        else { p->len = b; p->state = 2; }
        break;
    case 2:                                   /* type */
        p->type = b;
        p->idx = 0;
        p->state = p->len ? 3 : 4;
        break;
    case 3:                                   /* payload */
        p->buf[p->idx++] = b;
        if (p->idx >= p->len) p->state = 4;
        break;
    case 4: {                                 /* crc */
        uint8_t tmp[FRAME_MAX_PAYLOAD + 2];
        p->state = 0;
        tmp[0] = p->len;
        tmp[1] = p->type;
        memcpy(tmp + 2, p->buf, p->len);
        return crc8(tmp, (size_t)p->len + 2) == b;
    }
    }
    return 0;
}

/* printf to the PC over USART2 (no float formatting needed) */
static void console(const char *fmt, ...)
{
    char buf2[110];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf2, sizeof buf2, fmt, ap);
    va_end(ap);
    if (n > (int)sizeof buf2 - 1) n = (int)sizeof buf2 - 1;
    if (n > 0) HAL_UART_Transmit(&huart2, (uint8_t *)buf2, (uint16_t)n, 50);
}

static void sort_u32(uint32_t *a, uint16_t n)    /* insertion sort */
{
    for (uint16_t i = 1; i < n; i++) {
        uint32_t k = a[i];
        int j = (int)i - 1;
        while (j >= 0 && a[j] > k) { a[j + 1] = a[j]; j--; }
        a[j + 1] = k;
    }
}

static void print_stats(const char *label, uint32_t *a, uint16_t n)
{
    if (!n) { console("%s: no samples\r\n", label); return; }
    sort_u32(a, n);
    uint32_t med = (n & 1u) ? a[n / 2] : (a[n / 2 - 1] + a[n / 2]) / 2u;
    console("%s: n=%u min=%lu.%03lu med=%lu.%03lu max=%lu.%03lu ms\r\n", label, n,
            (unsigned long)(a[0] / 1000u),     (unsigned long)(a[0] % 1000u),
            (unsigned long)(med / 1000u),      (unsigned long)(med % 1000u),
            (unsigned long)(a[n - 1] / 1000u), (unsigned long)(a[n - 1] % 1000u));
}

/* ---------- sequence numbers and the catch-up buffer (Lecture 8, Act 9) ---------- */

/* is a newer than b? Unsigned subtraction, then a SIGNED test: correct across the wrap */
static inline int newer(uint16_t a, uint16_t b) { return (int16_t)(uint16_t)(a - b) > 0; }

static inline uint16_t le16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }

/* keep the reading; r->seq must already be next_seq */
static void log_reading(const reading_t *r)
{
    buf[next_seq % NBUF].r    = *r;
    buf[next_seq % NBUF].t_ms = HAL_GetTick();
    next_seq++;                               /* wraps from 65535 to 0 */
}

static void resend(entry_t *e)
{
    frame_send(&huart1, MSG_RESEND, &e->r, sizeof e->r);
}

/* the acknowledgement arrived over the air: resend everything after 'upto' */
//static void on_ack(uint16_t upto)
//{
//	(void)upto;
//	return;
//
//    uint32_t now = HAL_GetTick();
//    for (uint16_t s = (uint16_t)(upto + 1u); newer(next_seq, s); s++) {
//        if ((uint16_t)(next_seq - s) > NBUF) continue;           /* overwritten: gone for good */
//        entry_t *e = &buf[s % NBUF];
//        if (now - e->t_ms < RESEND_GRACE_MS) continue;           /* probably still in flight */
//        resend(e);
//        e->t_ms = now;
//    }
//}

static void on_ack(uint16_t upto)
{
#if CATCHUP_ENABLE
    rs_next   = (uint16_t)(upto + 1u);   /* walk from the first seq after the ack */
    rs_active = 1;                       /* resend_pump() sends them, one per RESEND_GAP_MS */
#else
    (void)upto;
#endif
}
/* called from the main loop: at most ONE resend every RESEND_GAP_MS, so board A's notify queue never overflows */
static void resend_pump(uint32_t now)
{
    if (!rs_active || (now - rs_last_ms) < RESEND_GAP_MS) return;
    while (newer(next_seq, rs_next)) {
        uint16_t s = rs_next++;
        if ((uint16_t)(next_seq - s) > NBUF) continue;           /* overwritten: gone for good */
        uint16_t k = (uint16_t)(s - SEQ_START);
        if (k < n_sent && seen[k]) continue;                     /* already received (live, after the gap) */
        entry_t *e = &buf[s % NBUF];
        if (now - e->t_ms < RESEND_GRACE_MS) continue;           /* probably still in flight */
        resend(e);
        e->t_ms = now;
        rs_last_ms = now;
        n_resent++;
        console("[%lu ms] < resend seq=%u\r\n", (unsigned long)now, (unsigned)s);
        return;
    }
    rs_active = 0;                                               /* nothing (more) to resend */
}
/* receive side: remember seq s and move rx_upto over every gap that is now filled */
static void rx_mark(uint16_t s)
{
    if (!newer(s, rx_upto)) return;                              /* old, or a duplicate */
    if ((uint16_t)(s - rx_upto) > NBUF) {                        /* gap bigger than the buffer: lost for good */
        rx_upto = (uint16_t)(s - 1u);
        memset(got, 0, sizeof got);
    }
    got[s & 0xFFu] = 1;
    while (got[(uint8_t)(rx_upto + 1u)]) {
        rx_upto++;
        got[(uint8_t)rx_upto] = 0;
    }
}

/* USART6 and USART1 receive: one byte per interrupt, feed the frame parser */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART6) {
        uint32_t now = __HAL_TIM_GET_COUNTER(&htim2);   /* timestamp first */
        rx6_bytes++;
        if (parser_feed(&p6, rx6_byte)) {
            rx6_frames++;                               /* any good-CRC frame */
            if (p6.type == MSG_REPORT && p6.len == sizeof(report_t)) {
                uint8_t next = (uint8_t)((q_head + 1u) % RXQ_LEN);
                if (next != q_tail) {
                    memcpy(&rxq[q_head].r, p6.buf, sizeof(report_t));
                    rxq[q_head].t_rx = now;
                    q_head = next;
                }
            } else if (p6.type == MSG_INTERVAL_ECHO && p6.len == 2) {
                echo_val  = le16(p6.buf);
                echo_t    = now;
                echo_flag = 1;
            }
        }
        HAL_UART_Receive_IT(&huart6, &rx6_byte, 1);
    } else if (huart->Instance == USART1) {
        if (parser_feed(&p1, rx1_byte) && p1.type == MSG_ACK && p1.len == 2) {
            ack_upto_rx = le16(p1.buf);                 /* came over the air, via board A */
            ack_flag    = 1;
        }
        HAL_UART_Receive_IT(&huart1, &rx1_byte, 1);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART6) {
        rx6_errs++;
        __HAL_UART_CLEAR_OREFLAG(huart);
        HAL_UART_Receive_IT(&huart6, &rx6_byte, 1);
    } else if (huart->Instance == USART1) {
        __HAL_UART_CLEAR_OREFLAG(huart);
        HAL_UART_Receive_IT(&huart1, &rx1_byte, 1);
    }
}


/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM2_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART6_UART_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_Base_Start(&htim2);                     /* free-running 1 MHz timer */
    HAL_UART_Receive_IT(&huart6, &rx6_byte, 1);     /* listen to board B */
    HAL_UART_Receive_IT(&huart1, &rx1_byte, 1);     /* NEW: listen to board A (the ack) */
    console("\r\nLab 7 host ready: %u readings, one every %u ms\r\n",
            N_READINGS, SEND_PERIOD_MS);
    console("catch-up %s\r\n", CATCHUP_ENABLE ? "ON" : "OFF");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {


	   uint32_t now_ms = HAL_GetTick();

	    /* ---- 1. hand a new reading to board A, keep a copy, start the clock ---- */
	    if (now_ms >= START_DELAY_MS && n_sent < N_READINGS &&
	        (now_ms - last_send_ms) >= SEND_PERIOD_MS) {
	        reading_t r;
	        r.seq      = next_seq;
	        r.temp_c   = 21.37f + 0.01f * (float)(n_sent % 100u);
	        r.rh_pct   = 48.20f;
	        r.soil_pct = 31.5f;
	        r.batt_mv  = 3712;

	        uint16_t k = (uint16_t)(r.seq - SEQ_START);          /* run index 0..N_READINGS-1 */
	        log_reading(&r);                                     /* the catch-up buffer */
	        t_sent[k] = __HAL_TIM_GET_COUNTER(&htim2);           /* Start */
	        frame_send(&huart1, MSG_READING, &r, sizeof r);
	        n_sent++;
	        last_send_ms = now_ms;
	    }

	    /* ---- 2. report each reading board B hands back ---- */
	    while (q_tail != q_head) {
	        rx_item_t it = rxq[q_tail];
	        q_tail = (uint8_t)((q_tail + 1u) % RXQ_LEN);

	        uint16_t s = it.r.seq;
	        uint16_t k = (uint16_t)(s - SEQ_START);
	        if (k >= n_sent) continue;                           /* garbage */
	        rx_mark(s);                                          /* feeds the acknowledgement */
	        if (seen[k]) continue;                               /* duplicate (a resend we already had) */
	        seen[k] = 1;

//	        uint32_t dt = it.t_rx - t_sent[k];                   /* Stop: wraps safely */
//	        if (n_recv < N_READINGS) latency[n_recv] = dt;
//	        n_recv++;
//
//	        int t = it.r.temp_x100;
//	        console("> seq=%u t=%s%d.%02d dt=%lu.%03lu ms rssi=%d dBm\r\n",
//	                s, (t < 0) ? "-" : "", abs(t) / 100, abs(t) % 100,
//	                (unsigned long)(dt / 1000u), (unsigned long)(dt % 1000u),
//	                it.r.rssi);
	        uint32_t dt = it.t_rx - t_sent[k];                   /* Stop: wraps safely */
	        if (dt > LATE_US) {                                  /* catch-up reading */
	            n_late++;
	            if (dt > late_max) late_max = dt;
	        } else if (n_lat < N_READINGS) {
	            latency[n_lat++] = dt;                           /* live reading */
	        }
	        n_recv++;

	        if (newer(s, exp_seq))
	            console("[%lu ms] GAP: seq %u..%u missing (%u readings)\r\n", (unsigned long)HAL_GetTick(),
	                    (unsigned)exp_seq, (unsigned)(uint16_t)(s - 1u), (unsigned)(uint16_t)(s - exp_seq));
	        if (!newer(exp_seq, s)) exp_seq = (uint16_t)(s + 1u);

	        int t = it.r.temp_x100;
	        console("> seq=%u t=%s%d.%02d dt=%lu.%03lu ms rssi=%d dBm%s\r\n",
	                s, (t < 0) ? "-" : "", abs(t) / 100, abs(t) % 100,
	                (unsigned long)(dt / 1000u), (unsigned long)(dt % 1000u),
	                it.r.rssi, (dt > LATE_US) ? " LATE" : "");
	    }

	    /* ---- 3. acknowledgement: tell board B what we have (B writes it to A over the air) ---- */
	    if (!summary_done && n_sent > 0 && (now_ms - last_ack_ms) >= ACK_PERIOD_MS) {
	        last_ack_ms = now_ms;
	        frame_send(&huart6, MSG_ACK, &rx_upto, sizeof rx_upto);
	    }

	    /* ---- 4. the same number came back over the air from board A: resend what is missing ---- */

	    if (ack_flag) {
	        ack_flag = 0;
	        on_ack(ack_upto_rx);
	    }
		#if CATCHUP_ENABLE
	    		resend_pump(now_ms);
		#endif

	    /* ---- 5. summary after the last reading has had time to arrive ---- */
	    if (!summary_done && n_sent == N_READINGS && (now_ms - last_send_ms) > SUMMARY_WAIT_MS) {
	        summary_done = 1;
	        uint16_t lost = (uint16_t)(N_READINGS - n_recv);     /* counted from the seq numbers */

	        console("dbg: bytes=%lu frames=%lu errs=%lu\r\n",
	                (unsigned long)rx6_bytes, (unsigned long)rx6_frames, (unsigned long)rx6_errs);

	        console("\r\n--- done: sent %u, received %u, lost %u ---\r\n",
	                n_sent, n_recv, lost);
	        if (lost) {
	            console("missing seq:");
	            for (uint16_t i = 0; i < N_READINGS; i++)
	                if (!seen[i]) console(" %u", (unsigned)(SEQ_START + i));
	            console("\r\n");
	        }
//	        if (n_recv) {
//	            sort_u32(latency, n_recv);
//	            uint32_t med = (n_recv & 1u) ? latency[n_recv / 2]
//	                         : (latency[n_recv / 2 - 1] + latency[n_recv / 2]) / 2u;
//	            uint32_t mn  = latency[0];
//	            uint32_t mx  = latency[n_recv - 1];
//	            uint32_t p90 = latency[(n_recv * 9u + 9u) / 10u - 1u];   /* nearest-rank 90th percentile */
//	            uint64_t sum = 0;
//	            for (uint16_t i = 0; i < n_recv; i++) sum += latency[i];
//	            uint32_t mean = (uint32_t)(sum / n_recv);
//
//	            console("min    = %lu.%03lu ms\r\n", (unsigned long)(mn   / 1000u), (unsigned long)(mn   % 1000u));
//	            console("median = %lu.%03lu ms\r\n", (unsigned long)(med  / 1000u), (unsigned long)(med  % 1000u));
//	            console("mean   = %lu.%03lu ms\r\n", (unsigned long)(mean / 1000u), (unsigned long)(mean % 1000u));
//	            console("p90    = %lu.%03lu ms\r\n", (unsigned long)(p90  / 1000u), (unsigned long)(p90  % 1000u));
//	            console("slowest= %lu.%03lu ms\r\n", (unsigned long)(mx   / 1000u), (unsigned long)(mx   % 1000u));
//	        }
	        if (n_lat) {
	            sort_u32(latency, n_lat);
	            uint32_t med = (n_lat & 1u) ? latency[n_lat / 2]
	                         : (latency[n_lat / 2 - 1] + latency[n_lat / 2]) / 2u;
	            uint32_t mn  = latency[0];
	            uint32_t mx  = latency[n_lat - 1];
	            uint32_t p90 = latency[(n_lat * 9u + 9u) / 10u - 1u];   /* nearest-rank 90th percentile */
	            uint64_t sum = 0;
	            for (uint16_t i = 0; i < n_lat; i++) sum += latency[i];
	            uint32_t mean = (uint32_t)(sum / n_lat);

	            console("min    = %lu.%03lu ms\r\n", (unsigned long)(mn   / 1000u), (unsigned long)(mn   % 1000u));
	            console("median = %lu.%03lu ms\r\n", (unsigned long)(med  / 1000u), (unsigned long)(med  % 1000u));
	            console("mean   = %lu.%03lu ms\r\n", (unsigned long)(mean / 1000u), (unsigned long)(mean % 1000u));
	            console("p90    = %lu.%03lu ms\r\n", (unsigned long)(p90  / 1000u), (unsigned long)(p90  % 1000u));
	            console("slowest= %lu.%03lu ms\r\n", (unsigned long)(mx   / 1000u), (unsigned long)(mx   % 1000u));
	        }
	        console("resent=%u late=%u late_max=%lu.%03lu ms\r\n", n_resent, n_late,
	                (unsigned long)(late_max / 1000u), (unsigned long)(late_max % 1000u));
	        if (RT_TEST) console("reverse-path test starts: %u writes, one every %u ms\r\n", RT_TRIALS, RT_PERIOD_MS);
	    }

	    /* ---- 6. Lab 7b reverse path: STM32 -> B -> (write) -> A -> (notify) -> B -> STM32 ---- */
	    if (RT_TEST && summary_done && !rt_done) {
	        if (echo_flag) {                                     /* A reported a value back */
	            echo_flag = 0;
	            uint16_t i = (uint16_t)(echo_val - 10u);         /* trial i writes the value 10 + i */
	            if (i < rt_sent && !rt_ok[i]) {
	                rt_ok[i] = 1;
	                rt_dt[rt_got++] = echo_t - rt_t0[i];
	                console("rt %u: value %u dt=%lu.%03lu ms\r\n", i, echo_val,
	                        (unsigned long)((echo_t - rt_t0[i]) / 1000u),
	                        (unsigned long)((echo_t - rt_t0[i]) % 1000u));
	            }
	        }
	        if (rt_sent < RT_TRIALS && (now_ms - rt_last_ms) >= RT_PERIOD_MS) {
	            rt_last_ms = now_ms;
	            uint16_t v = (uint16_t)(10u + rt_sent);          /* new sample interval, in seconds */
	            rt_t0[rt_sent] = __HAL_TIM_GET_COUNTER(&htim2);  /* Start */
	            rt_sent++;
	            frame_send(&huart6, MSG_SET_INTERVAL, &v, sizeof v);
	        } else if (rt_sent == RT_TRIALS && (now_ms - rt_last_ms) > 3000u) {
	            rt_done = 1;
	            console("--- reverse path: sent %u, answered %u ---\r\n", rt_sent, rt_got);
	            print_stats("round trip", rt_dt, rt_got);
	        }
	    }
}
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 83;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief USART6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART6_UART_Init(void)
{

  /* USER CODE BEGIN USART6_Init 0 */

  /* USER CODE END USART6_Init 0 */

  /* USER CODE BEGIN USART6_Init 1 */

  /* USER CODE END USART6_Init 1 */
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 115200;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART6_Init 2 */

  /* USER CODE END USART6_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
