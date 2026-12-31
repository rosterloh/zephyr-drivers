/*
 * Copyright (c) 2026 Richard Osterloh <richard.osterloh@gmail.com>
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT rosterloh_actuator_fake

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/sys/slist.h>
#include <zephyr/actuator/actuator.h>

#define FAKE_CB_POOL CONFIG_ACTUATOR_MAX_CALLBACKS_PER_DEVICE

struct fake_data {
	struct actuator_common_data common;
	struct actuator_cb_storage cb_storage;
	struct actuator_cb_node cb_pool[FAKE_CB_POOL];
	float last_setpoint;
	enum actuator_mode last_mode;
	enum actuator_drive_mode last_drive_mode;
	int stop_calls;
	int reference_rc; /* <0 fail after begin; >0 "succeed" without finishing */
	bool energised;
	bool stop_during_enable;   /* a concurrent stop lands while enable is in flight */
	bool stop_during_setpoint; /* likewise, while a setpoint write is in flight */
	const struct device *fault_during_clear; /* faults while this one's clear is in flight */
	int group_set_calls;
};

struct fake_config {
	struct actuator_cb_offsets cb_offsets; /* must be first */
	uint32_t caps;
};

static int fake_enable(const struct device *dev)
{
	struct fake_data *d = dev->data;

	if (d->stop_during_enable) {
		d->stop_during_enable = false;
		(void)actuator_stop(dev);
	}
	d->energised = true;
	return 0;
}

static int fake_disable(const struct device *dev)
{
	struct fake_data *d = dev->data;

	d->energised = false;
	return 0;
}

static int fake_stop(const struct device *dev)
{
	struct fake_data *d = dev->data;

	d->stop_calls++;
	d->energised = false;
	return 0;
}

static int fake_group_set_setpoints(const struct device *const *devs, size_t n,
				    enum actuator_mode mode, const float *values)
{
	for (size_t i = 0; i < n; i++) {
		struct fake_data *d = devs[i]->data;

		d->group_set_calls++;
		d->last_setpoint = values[i];
		d->last_mode = mode;
	}
	return 0;
}

static int fake_reference(const struct device *const *devs, size_t n)
{
	for (size_t i = 0; i < n; i++) {
		const struct fake_data *d = devs[i]->data;
		int rc = actuator_report_reference_begin(devs[i]);

		if (rc != 0) {
			return rc;
		}
		if (d->reference_rc != 0) {
			return d->reference_rc < 0 ? d->reference_rc : 0;
		}
		actuator_report_referenced(devs[i]);
	}
	return 0;
}

static int fake_clear_fault(const struct device *dev)
{
	struct fake_data *d = dev->data;
	const struct device *peer = d->fault_during_clear;

	if (peer != NULL) {
		d->fault_during_clear = NULL;
		actuator_report_state(peer, ACTUATOR_SM_EVT_FAULT, ACTUATOR_FAULT_DRIVER(0));
	}
	return 0;
}

static int fake_set_setpoint(const struct device *dev, enum actuator_mode mode, float value)
{
	struct fake_data *d = dev->data;

	if (d->stop_during_setpoint) {
		d->stop_during_setpoint = false;
		(void)actuator_stop(dev);
	}
	d->last_setpoint = value;
	d->last_mode = mode;
	d->energised = true;
	return 0;
}

static int fake_read_feedback(const struct device *dev, struct actuator_feedback *out)
{
	struct fake_data *d = dev->data;

	*out = (struct actuator_feedback){
		.valid_mask = ACTUATOR_FB_POSITION | ACTUATOR_FB_VELOCITY,
		.position = (d->last_mode == ACTUATOR_MODE_POSITION) ? d->last_setpoint : 0.0f,
		.velocity = (d->last_mode == ACTUATOR_MODE_VELOCITY) ? d->last_setpoint : 0.0f,
		.timestamp_us = (uint64_t)k_uptime_get() * 1000,
	};
	return 0;
}

static int fake_set_drive_mode(const struct device *dev, enum actuator_drive_mode mode)
{
	struct fake_data *d = dev->data;

	d->last_drive_mode = mode;
	return 0;
}

static DEVICE_API(actuator, fake_api) = {
	.enable = fake_enable,
	.disable = fake_disable,
	.clear_fault = fake_clear_fault,
	.stop = fake_stop,
	.reference = fake_reference,
	.set_setpoint = fake_set_setpoint,
	.read_feedback = fake_read_feedback,
	.set_drive_mode = fake_set_drive_mode,
	.group_set_setpoints = fake_group_set_setpoints,
};

static int fake_init(const struct device *dev)
{
	struct fake_data *d = dev->data;
	const struct fake_config *cfg = dev->config;

	d->common.state = ACTUATOR_STATE_DISABLED;
	d->common.caps = cfg->caps;
	d->cb_storage.pool = d->cb_pool;
	d->cb_storage.pool_n = FAKE_CB_POOL;
	atomic_set(&d->cb_storage.used, 0);
	sys_slist_init(&d->cb_storage.list);
	return 0;
}

#define FAKE_DEFINE(inst)                                                                          \
	static struct fake_data fake_data_##inst;                                                  \
	static const struct fake_config fake_config_##inst = {                                     \
		.cb_offsets =                                                                      \
			{                                                                          \
				.storage_offset = offsetof(struct fake_data, cb_storage),          \
			},                                                                         \
		.caps = DT_INST_PROP(inst, capabilities),                                          \
	};                                                                                         \
	DEVICE_DT_INST_DEFINE(inst, fake_init, NULL, &fake_data_##inst, &fake_config_##inst,       \
			      POST_KERNEL, CONFIG_ACTUATOR_INIT_PRIORITY, &fake_api);

DT_INST_FOREACH_STATUS_OKAY(FAKE_DEFINE)

void fake_force_fault(const struct device *dev)
{
	actuator_report_state(dev, ACTUATOR_SM_EVT_FAULT, ACTUATOR_FAULT_DRIVER(0));
}

enum actuator_drive_mode fake_get_drive_mode(const struct device *dev)
{
	const struct fake_data *d = dev->data;

	return d->last_drive_mode;
}

int fake_stop_calls(const struct device *dev)
{
	const struct fake_data *d = dev->data;

	return d->stop_calls;
}

void fake_set_reference_rc(const struct device *dev, int rc)
{
	struct fake_data *d = dev->data;

	d->reference_rc = rc;
}

bool fake_is_energised(const struct device *dev)
{
	const struct fake_data *d = dev->data;

	return d->energised;
}

void fake_stop_during_enable(const struct device *dev)
{
	struct fake_data *d = dev->data;

	d->stop_during_enable = true;
}

void fake_stop_during_setpoint(const struct device *dev)
{
	struct fake_data *d = dev->data;

	d->stop_during_setpoint = true;
}

void fake_fault_during_clear(const struct device *dev, const struct device *peer)
{
	struct fake_data *d = dev->data;

	d->fault_during_clear = peer;
}

int fake_group_set_calls(const struct device *dev)
{
	const struct fake_data *d = dev->data;

	return d->group_set_calls;
}
