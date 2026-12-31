/*
 * Copyright (c) 2026 Richard Osterloh <richard.osterloh@gmail.com>
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/ztest.h>
#include <zephyr/device.h>
#include <zephyr/actuator/actuator.h>
#include <drivers/dynamixel.h>

#include "fake_bus.h"

#define DXL_BUS_NODE   DT_NODELABEL(dxl_bus)
#define DXL_UART_NODE  DT_PARENT(DXL_BUS_NODE)
#define DXL_IFACE_NAME DEVICE_DT_NAME(DXL_BUS_NODE)

#define FAKE_BUS_RXWAIT_TO_US 10000U

#define ALPHA DEVICE_DT_GET(DT_NODELABEL(alpha))

static const struct device *uart_dev = DEVICE_DT_GET(DXL_UART_NODE);

static struct fake_bus bus;
static int iface;

static void sp_before_each(void *fixture)
{
	ARG_UNUSED(fixture);

	const uint8_t ids[] = {1, 2};
	struct dxl_iface_param p = {
		.rx_timeout = FAKE_BUS_RXWAIT_TO_US,
		.serial = {.baud = 115200, .parity = UART_CFG_PARITY_NONE},
	};

	fake_bus_init(&bus, ids, ARRAY_SIZE(ids));
	fake_bus_attach(&bus, uart_dev);

	iface = dxl_iface_get_by_name(DXL_IFACE_NAME);
	zassert_true(iface >= 0, "iface lookup failed: %d", iface);
	zassert_ok(dxl_init(iface, p), "dxl_init failed");
}

static void sp_after_each(void *fixture)
{
	ARG_UNUSED(fixture);
	dxl_disable(iface);
}

ZTEST_SUITE(dxl_actuator_sp, NULL, NULL, sp_before_each, sp_after_each, NULL);

ZTEST(dxl_actuator_sp, test_set_position_writes_to_bus)
{
	struct fake_servo *s = fake_bus_get(&bus, 1);

	zassert_not_null(s, "servo 1 not found");
	s->last_tx_len = 0;
	s->last_instruction = 0;

	zassert_ok(actuator_enable(ALPHA));
	zassert_ok(actuator_set_position(ALPHA, 1.5707963f)); /* pi/2 */

	/* fake_bus callback drains TX data — verify via captured last_instruction.
	 * set_position issues a WRITE (0x03) instruction for GOAL_POSITION.
	 */
	zassert_true(s->last_tx_len > 0, "expected dynamixel bus traffic, got last_tx_len=%u",
		     s->last_tx_len);
}

ZTEST(dxl_actuator_sp, test_disable_writes_torque_off)
{
	struct fake_servo *s = fake_bus_get(&bus, 1);

	zassert_not_null(s, "servo 1 not found");

	/* Enable first so there's an active state to disable. */
	zassert_ok(actuator_enable(ALPHA));

	s->last_tx_len = 0;
	s->last_instruction = 0;

	zassert_ok(actuator_disable(ALPHA));

	/* disable issues a WRITE for TORQUE_ENABLE=0 */
	zassert_true(s->last_tx_len > 0, "disable should write TORQUE_ENABLE=0 to the bus");
}

/* A faulted servo sets the alert bit in every reply */
ZTEST(dxl_actuator_sp, test_feedback_reports_servo_fault)
{
	struct actuator_feedback fb = {0};

	fake_bus_set_u8(&bus, 1, 70 /* HARDWARE_ERROR_STATUS */, DXL_OVERLOAD_ERR);
	fake_bus_get(&bus, 1)->error_byte = DXL_ALERT;

	zassert_ok(actuator_read_feedback(ALPHA, &fb));
	zassert_equal(fb.fault_flags, ACTUATOR_FAULT_OVERLOAD);
	zassert_true(fb.valid_mask & ACTUATOR_FB_POSITION);
	zassert_equal(actuator_get_state(ALPHA), ACTUATOR_STATE_FAULT);

	/* Only a reboot clears it in the servo */
	fake_bus_get(&bus, 1)->error_byte = 0;
	zassert_ok(actuator_clear_fault(ALPHA));
	zassert_equal(fake_bus_get(&bus, 1)->last_instruction, 0x08 /* REBOOT */);
	zassert_equal(actuator_get_state(ALPHA), ACTUATOR_STATE_DISABLED);
}

ZTEST(dxl_actuator_sp, test_feedback_reports_unmapped_fault)
{
	struct actuator_feedback fb = {0};

	fake_bus_set_u8(&bus, 1, 70 /* HARDWARE_ERROR_STATUS */, BIT(3) /* motor encoder */);
	fake_bus_get(&bus, 1)->error_byte = DXL_ALERT;

	int err = actuator_read_feedback(ALPHA, &fb);
	enum actuator_state state = actuator_get_state(ALPHA);

	/* The device is shared: clear before any check can end the test */
	fake_bus_get(&bus, 1)->error_byte = 0;
	(void)actuator_clear_fault(ALPHA);

	zassert_ok(err);
	zassert_equal(fb.fault_flags, ACTUATOR_FAULT_DRIVER(0));
	zassert_equal(state, ACTUATOR_STATE_FAULT);
}

ZTEST(dxl_actuator_sp, test_polls_while_enabled)
{
	struct actuator_feedback fb = {0};
	struct fake_servo *s = fake_bus_get(&bus, 1);

	fake_bus_set_u8(&bus, 1, 146 /* PRESENT_TEMPERATURE */, 31);
	zassert_ok(actuator_enable(ALPHA));
	k_msleep(150); /* Time for the first poll only, the default period being 100 ms */

	zassert_ok(actuator_get_feedback(ALPHA, &fb));
	zassert_true(fb.valid_mask & ACTUATOR_FB_TEMPERATURE, "never polled");
	zassert_equal((int)fb.temperature, 31);

	zassert_ok(actuator_disable(ALPHA));
	k_msleep(50);
	s->last_tx_len = 0;
	k_msleep(250);
	zassert_equal(s->last_tx_len, 0, "polled while disabled");
}

ZTEST(dxl_actuator_sp, test_polling_notices_fault)
{
	enum actuator_state state;

	zassert_ok(actuator_enable(ALPHA));
	fake_bus_set_u8(&bus, 1, 70 /* HARDWARE_ERROR_STATUS */, DXL_OVERLOAD_ERR);
	fake_bus_get(&bus, 1)->error_byte = DXL_ALERT;
	k_msleep(250);
	state = actuator_get_state(ALPHA);

	/* The device is shared: clear before any check can end the test */
	fake_bus_get(&bus, 1)->error_byte = 0;
	(void)actuator_clear_fault(ALPHA);
	(void)actuator_disable(ALPHA);

	zassert_equal(state, ACTUATOR_STATE_FAULT);
}
