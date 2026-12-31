/*
 * Copyright (c) 2026 Richard Osterloh <richard.osterloh@gmail.com>
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/ztest.h>
#include <zephyr/device.h>
#include <zephyr/actuator/actuator.h>
#include <zephyr/actuator/actuator_group.h>
#include <drivers/dynamixel.h>

#include "fake_bus.h"

#define DXL_BUS_NODE   DT_NODELABEL(dxl_bus)
#define DXL_UART_NODE  DT_PARENT(DXL_BUS_NODE)
#define DXL_IFACE_NAME DEVICE_DT_NAME(DXL_BUS_NODE)

#define FAKE_BUS_RXWAIT_TO_US 10000U

#define ALPHA DEVICE_DT_GET(DT_NODELABEL(alpha))
#define BETA  DEVICE_DT_GET(DT_NODELABEL(beta))

ACTUATOR_GROUP_DEFINE(arm, ALPHA, BETA);

static const struct device *uart_dev = DEVICE_DT_GET(DXL_UART_NODE);

static struct fake_bus bus;
static int iface;

static void grp_before_each(void *fixture)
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

static void grp_after_each(void *fixture)
{
	ARG_UNUSED(fixture);

	/* The devices and the group outlive the test. Healthy members refuse the
	 * clear, so only the resulting state is checked.
	 */
	fake_bus_get(&bus, 1)->error_byte = 0;
	fake_bus_get(&bus, 1)->drop_response = false;
	(void)actuator_group_clear_fault(&arm);
	(void)actuator_group_set_fault_policy(&arm, ACTUATOR_GROUP_POLICY_ISOLATE);
	zassert_not_equal(actuator_get_state(ALPHA), ACTUATOR_STATE_FAULT);
	zassert_not_equal(actuator_get_state(BETA), ACTUATOR_STATE_FAULT);
	/* Or they go on polling through the next test */
	(void)actuator_group_disable(&arm);
	dxl_disable(iface);
}

ZTEST_SUITE(dxl_actuator_grp, NULL, NULL, grp_before_each, grp_after_each, NULL);

ZTEST(dxl_actuator_grp, test_group_set_position_succeeds)
{
	struct fake_servo *s0 = fake_bus_get(&bus, 1);
	struct fake_servo *s1 = fake_bus_get(&bus, 2);

	zassert_not_null(s0, "servo 1 not found");
	zassert_not_null(s1, "servo 2 not found");

	zassert_ok(actuator_group_enable(&arm));

	s0->last_tx_len = 0;
	s0->last_instruction = 0;
	s1->last_tx_len = 0;
	s1->last_instruction = 0;

	const float goals[] = {1.0f, -1.0f};
	int err = actuator_group_set_position(&arm, goals);

	zassert_ok(err, "group_set_position rc=%d", err);

	/* SYNC_WRITE is fire-and-forget; yield for TX FIFO drain before asserting. */
	k_sleep(K_MSEC(2));

	/* SYNC_WRITE is broadcast: fake_bus captures the packet in all servos. */
	zassert_true(s0->last_tx_len > 0, "expected SYNC_WRITE bus traffic, got last_tx_len=%u",
		     s0->last_tx_len);
}

ZTEST(dxl_actuator_grp, test_group_feedback_with_servo_fault)
{
	struct actuator_feedback fb[2] = {0};

	fake_bus_set_u8(&bus, 1, 70 /* HARDWARE_ERROR_STATUS */, DXL_OVERLOAD_ERR);
	fake_bus_get(&bus, 1)->error_byte = DXL_ALERT;

	zassert_ok(actuator_group_read_feedback(&arm, fb));
	zassert_equal(fb[0].valid_mask, ACTUATOR_FB_POSITION);
	zassert_equal(fb[1].valid_mask, ACTUATOR_FB_POSITION);
	zassert_equal(fb[0].fault_flags, ACTUATOR_FAULT_OVERLOAD);
	zassert_equal(actuator_get_state(ALPHA), ACTUATOR_STATE_FAULT);

	zassert_equal(fb[1].fault_flags, 0);
	zassert_not_equal(actuator_get_state(BETA), ACTUATOR_STATE_FAULT);
	/* No status read for the healthy member */
	zassert_equal(fake_bus_get(&bus, 2)->last_addr, 132 /* PRESENT_POSITION */);
}

ZTEST(dxl_actuator_grp, test_group_feedback_applies_fault_policy)
{
	struct actuator_feedback fb[2] = {0};

	zassert_ok(actuator_group_set_fault_policy(&arm, ACTUATOR_GROUP_POLICY_ESTOP));
	fake_bus_set_u8(&bus, 1, 70 /* HARDWARE_ERROR_STATUS */, DXL_OVERLOAD_ERR);
	fake_bus_get(&bus, 1)->error_byte = DXL_ALERT;

	zassert_ok(actuator_group_read_feedback(&arm, fb));
	zassert_equal(actuator_group_enable(&arm), -EPERM, "group not latched");
}

ZTEST(dxl_actuator_grp, test_group_feedback_with_unmapped_fault)
{
	struct actuator_feedback fb[2] = {0};

	fake_bus_set_u8(&bus, 1, 70 /* HARDWARE_ERROR_STATUS */, BIT(3) /* motor encoder */);
	fake_bus_get(&bus, 1)->error_byte = DXL_ALERT;

	zassert_ok(actuator_group_read_feedback(&arm, fb));
	zassert_equal(fb[0].fault_flags, ACTUATOR_FAULT_DRIVER(0));
	zassert_equal(actuator_get_state(ALPHA), ACTUATOR_STATE_FAULT);
}

static void mute_servo(struct k_timer *timer)
{
	struct fake_servo *s = k_timer_user_data_get(timer);

	s->drop_response = true;
}

ZTEST(dxl_actuator_grp, test_group_feedback_with_unreadable_fault)
{
	static K_TIMER_DEFINE(mute_timer, mute_servo, NULL);
	struct actuator_feedback fb[2] = {0};
	struct fake_servo *s = fake_bus_get(&bus, 1);

	fake_bus_set_u8(&bus, 1, 70 /* HARDWARE_ERROR_STATUS */, DXL_OVERLOAD_ERR);
	s->error_byte = DXL_ALERT;

	/* After servo 1 answers the SYNC_READ, before servo 2 does */
	k_timer_user_data_set(&mute_timer, s);
	k_timer_start(&mute_timer, K_USEC(FAKE_BUS_SLOT_GAP_US / 2), K_NO_WAIT);

	zassert_ok(actuator_group_read_feedback(&arm, fb));
	zassert_equal(fb[0].valid_mask, ACTUATOR_FB_POSITION);
	zassert_equal(fb[0].fault_flags, ACTUATOR_FAULT_DRIVER(0));
	zassert_equal(actuator_get_state(ALPHA), ACTUATOR_STATE_FAULT);
}
