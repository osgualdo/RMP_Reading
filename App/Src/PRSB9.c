
#include "PRSB9.h"
#include "main.h"
#include "uart_transmit.h"
#include "motor.h"
#include "encoder.h"

#define PRBS_LEN    511
#define T_BIT_MS    100
#define T_START_MS  1000
#define PRBS_PERIODS 3      /* 3N: transitorio + identificacion + validacion */
#define T_END_MS    (T_START_MS + PRBS_PERIODS * PRBS_LEN * T_BIT_MS)
#define PERIOD_MS   10      /* logging / RPM sample period */
#define DUTY_LOW_DEFAULT   0
#define DUTY_HIGH_DEFAULT  74

static uint8_t  active = 0;
static uint32_t t0 = 0;           /* tick when the test was started */
static uint32_t last_sample = 0;
static int16_t  last_count = 0;   /* encoder counter at last sample */
static int      duty_cycle = 0;
static int      duty_low  = DUTY_LOW_DEFAULT;
static int      duty_high = DUTY_HIGH_DEFAULT;

float mtr_rpm_real = 0;
float mtr_rpm_modelo = 0;

static uint16_t lfsr = 0x1FF;     /* 9-bit LFSR initialized to all ones */
static uint32_t bit_count = 0;
static uint8_t  level = 0;

static uint8_t prbs9_next(void)
{
	uint8_t out = lfsr & 1;
	uint16_t fb = ((lfsr >> 8) ^ (lfsr >> 4)) & 1;
	lfsr = ((lfsr << 1) | fb) & 0x1FF; /* keep it 9 bits */
	return out;
}

/* Arm the test. Call once (from the CLI); prbs9_poll() then runs it. */
void prbs9_start(int low, int high)
{
	duty_low  = low;
	duty_high = high;
	lfsr = 0x1FF;
	bit_count = 0;
	level = 0;
	duty_cycle = 0;
	mtr_rpm_real = 0;

	t0 = HAL_GetTick();
	last_sample = t0;
	last_count = encoder_get_count();
	active = 1;
}

uint8_t prbs9_busy(void)
{
	return active;
}

/* Call repeatedly from app_loop(). Does nothing while the test is idle. */
void prbs9_poll(void)
{
	if (!active)
		return;

	uint32_t now = HAL_GetTick();
	uint32_t t = now - t0;            /* time since test start */

	if ((now - last_sample) >= PERIOD_MS)
	{
		uint32_t dt = now - last_sample;
		last_sample += PERIOD_MS;     /* fixed 10 ms grid: a late sample doesn't shift the rest */

		int16_t count = encoder_get_count();
		int16_t delta = (int16_t)(count - last_count);   /* handles wrap-around */
		last_count = count;

		mtr_rpm_real = ((float)delta * 60000.0f) / ((float)dt * (float)encoder_get_cpr());
		uart_transmit(t, duty_cycle, delta);
	}

	if (t <= T_START_MS)
	{
		duty_cycle = duty_low;        /* settle at the operating point before the PRBS */
	}
	else if (t < T_END_MS)
	{
		/* PRBS9 */
		uint32_t k = (t - T_START_MS) / T_BIT_MS;

		while (bit_count <= k)
		{
			level = prbs9_next();
			bit_count++;
		}

		duty_cycle = level ? duty_high : duty_low;
	}
	else
	{
		duty_cycle = 0;
		motor_stop();
		uart_end();
		active = 0;
		return;
	}

	motor_set((float)duty_cycle);
}
