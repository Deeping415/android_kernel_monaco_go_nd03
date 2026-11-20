// SPDX-License-Identifier: GPL-2.0
#include <linux/input.h>
#include <linux/debugfs.h>
#include <linux/seq_file.h>
#include <linux/kobject.h>
#include <linux/kernel.h>
#include <linux/mutex.h>
#include <linux/printk.h>
#include <linux/sysfs.h>
#include <linux/timekeeping.h>
#include <linux/uaccess.h>
#include <linux/user_namespace.h>
#include <linux/workqueue.h>
#include <asm/unaligned.h>

#include "bbd.h"

#define GO03_SENSOR_COUNT 26
#define GO03_SENSOR_RECORD_SIZE 173
#define GO03_SENSOR_NAMED_RECORD_SIZE 209
#define GO03_MAX_PACKET_SIZE 65536
#define GO03_SENSOR_VALUE_COUNT 16
#define GO03_SENSOR_COUNT_OFFSET 68
#define GO03_SENSOR_TIME_LO_OFFSET 96
#define GO03_SENSOR_TIME_HI_OFFSET 100
#define GO03_SENSOR_ACCURACY_OFFSET 104
#define GO03_CALIBRATION_SIZE 14

struct go03_sensor_desc {
	const char *name;
	const char *group;
};

struct go03_sensor_state {
	struct input_dev *input;
	struct kobject control_kobj;
	bool control_added;
	struct attribute_group group;
	struct attribute *attrs[4];
	struct kobj_attribute attr_enable;
	struct kobj_attribute attr_polling_rate;
	struct kobj_attribute attr_scale;
	int index;
	int enabled;
	int polling_rate;
	int scale;
};

static const struct go03_sensor_desc go03_sensors[GO03_SENSOR_COUNT] = {
	{ "Bbd Accelerometer Sensor", "accel" },
	{ "Bbd Gyroscope Sensor", "gyro" },
	{ "Bbd Heart_rate Sensor", "heart_rate" },
	{ "Bbd Temp_other Sensor", "temp_other" },
	{ "Bbd Spo2 Sensor", "spo2" },
	{ "Bbd Wear_status Sensor", "wear_status" },
	{ "Bbd Ppg Sensor", "ppg" },
	{ "Bbd Step_counter Sensor", "step_counter" },
	{ "Bbd Motion_state Sensor", "motion_state" },
	{ "Bbd Hand_wakeup Sensor", "hand_wakeup" },
	{ "Bbd Start_stop Sensor", "start_stop" },
	{ "Bbd Calorie Sensor", "calorie" },
	{ "Bbd Exercise_duration Sensor", "exercise_duration" },
	{ "Bbd Motion_notify Sensor", "motion_notify" },
	{ "Bbd High_cbt_notify Sensor", "high_cbt_notify" },
	{ "Bbd Rest_hr_notify Sensor", "rest_hr_notify" },
	{ "Bbd Rri Sensor", "rri" },
	{ "Bbd Modem_motion_detect Sensor", "modem_motion_detect" },
	{ "Bbd Magn Sensor", "magn" },
	{ "Bbd Emotion Sensor", "emotion" },
	{ "Bbd Bad_wear_notify Sensor", "bad_wear_notify" },
	{ "Bbd Pressure Sensor", "pressure" },
	{ "Bbd Orientation Sensor", "orientation" },
	{ "Bbd Rotation Vector Sensor", "rotation_vector" },
	{ "Bbd Body Ambient Temp Sensor", "body_ambient_temp" },
	{ "Bbd Pressure Temp Sensor", "pressure_temp" },
};

static struct go03_sensor_state go03_state[GO03_SENSOR_COUNT];
static DEFINE_MUTEX(go03_packet_lock);
static DEFINE_MUTEX(go03_enable_lock);
static unsigned char go03_packet[GO03_MAX_PACKET_SIZE];
static size_t go03_packet_len;
static unsigned int go03_packet_chunks;
static unsigned int go03_packet_seq;
static unsigned int go03_enabled_count;
static struct delayed_work go03_config_work;
static bool go03_initialized;
static DEFINE_MUTEX(go03_calibration_lock);
static unsigned char go03_calibration[GO03_CALIBRATION_SIZE];
static bool go03_calibration_valid;
static u32 go03_adsp_stage;
static struct dentry *go03_debugfs;
static struct {
	unsigned long rx_packets;
	unsigned long rejected;
	unsigned long messages;
	unsigned long modules[256];
	unsigned long records[GO03_SENSOR_COUNT];
	size_t last_size;
	int last_error;
	unsigned long mcu_boots;
	unsigned long time_syncs;
	unsigned long calibration_updates;
	unsigned long adsp_syncs;
} go03_diagnostics;

#define GO03_CAPTURE_SIZE (128 * 1024)
static unsigned char go03_capture[GO03_CAPTURE_SIZE];
static size_t go03_capture_len;
static bool go03_capture_enabled;
static bool go03_capture_full;

static int go03_stats_show(struct seq_file *s, void *unused)
{
	unsigned int i;

	mutex_lock(&go03_packet_lock);
	seq_printf(s, "rx_packets=%lu messages=%lu rejected=%lu last_error=%d last_size=%zu\n",
		go03_diagnostics.rx_packets, go03_diagnostics.messages,
		go03_diagnostics.rejected, go03_diagnostics.last_error,
		go03_diagnostics.last_size);
	seq_printf(s, "capture_enabled=%u capture_bytes=%zu capture_full=%u\n",
		go03_capture_enabled, go03_capture_len, go03_capture_full);
	seq_printf(s, "mcu_boots=%lu time_syncs=%lu calibration_updates=%lu calibration_valid=%u\n",
		go03_diagnostics.mcu_boots, READ_ONCE(go03_diagnostics.time_syncs),
		go03_diagnostics.calibration_updates, READ_ONCE(go03_calibration_valid));
	seq_printf(s, "adsp_stage=%u adsp_syncs=%lu\n", READ_ONCE(go03_adsp_stage),
		READ_ONCE(go03_diagnostics.adsp_syncs));
	for (i = 0; i < ARRAY_SIZE(go03_diagnostics.modules); i++)
		if (go03_diagnostics.modules[i])
			seq_printf(s, "module=0x%02x messages=%lu\n",
				i, go03_diagnostics.modules[i]);
	for (i = 0; i < GO03_SENSOR_COUNT; i++)
		seq_printf(s, "sensor=%u name=%s enabled=%d period=%d scale=%d records=%lu\n",
			i, go03_sensors[i].group, READ_ONCE(go03_state[i].enabled),
			READ_ONCE(go03_state[i].polling_rate), READ_ONCE(go03_state[i].scale),
			go03_diagnostics.records[i]);
	mutex_unlock(&go03_packet_lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(go03_stats);

static ssize_t go03_capture_read(struct file *file, char __user *buf,
		size_t size, loff_t *pos)
{
	ssize_t ret;

	mutex_lock(&go03_packet_lock);
	ret = simple_read_from_buffer(buf, size, pos, go03_capture, go03_capture_len);
	mutex_unlock(&go03_packet_lock);
	return ret;
}

static ssize_t go03_capture_write(struct file *file, const char __user *buf,
		size_t size, loff_t *pos)
{
	bool enabled;
	int ret = kstrtobool_from_user(buf, size, &enabled);

	if (ret)
		return ret;
	mutex_lock(&go03_packet_lock);
	if (enabled) {
		go03_capture_len = 0;
		go03_capture_full = false;
	}
	go03_capture_enabled = enabled;
	mutex_unlock(&go03_packet_lock);
	return size;
}

static const struct file_operations go03_capture_fops = {
	.owner = THIS_MODULE,
	.read = go03_capture_read,
	.write = go03_capture_write,
	.llseek = default_llseek,
};

static ssize_t go03_send_module_payload(unsigned int module, unsigned int command,
		const unsigned char *payload, size_t size)
{
	unsigned char frame[37] = { 0 };
	ssize_t ret;

	if (!size || size > 16 || command > 255 || module > 255)
		return -EINVAL;
	put_unaligned_le16(size + 19, frame);
	frame[2] = 0xaa;
	frame[3] = 0x01;
	frame[4] = 0x01;
	frame[5] = 0xfe;
	frame[6] = 0x10;
	frame[7] = module;
	frame[8] = 0x01;
	frame[9] = 0x00;
	frame[10] = 0x00;
	put_unaligned_le16(size + 4, frame + 11);
	frame[13] = command;
	frame[14] = size;
	frame[15] = 0x01;
	frame[16] = 0x00;
	memcpy(frame + 17, payload, size);
	put_unaligned_le16(0xeeee, frame + 19 + size);
	ret = bbd_on_read(BBD_MINOR_SENSOR, frame, size + 21);
	if (ret != (ssize_t)(size + 21))
		return ret < 0 ? ret : -ENOSPC;
	return ret;
}

static ssize_t go03_send_config_payload(unsigned int command,
		const unsigned char *payload, size_t size)
{
	return go03_send_module_payload(2, command, payload, size);
}

int bbd_go03_sync_adsp_stage(void)
{
	unsigned char payload[4];
	ssize_t ret;

	mutex_lock(&go03_enable_lock);
	put_unaligned_le32(READ_ONCE(go03_adsp_stage), payload);
	ret = go03_send_module_payload(6, 131, payload, sizeof(payload));
	if (ret >= 0)
		go03_diagnostics.adsp_syncs++;
	mutex_unlock(&go03_enable_lock);
	return ret < 0 ? ret : 0;
}

static bool go03_has_polling_rate(unsigned int sensor)
{
	/* Matches the OEM attribute_group array, not the advertised HAL rates. */
	return sensor < 2 || sensor == 10 || sensor == 18 ||
		sensor == 22 || sensor == 23;
}

static ssize_t go03_send_sensor_config(unsigned int sensor, unsigned int value,
		unsigned int command, unsigned int value_offset)
{
	unsigned char payload[16] = { 0 };
	struct go03_sensor_state *state;

	if (sensor >= GO03_SENSOR_COUNT || value_offset > 12 || value_offset & 3)
		return -EINVAL;
	state = &go03_state[sensor];
	put_unaligned_le32(sensor, payload);
	put_unaligned_le32(READ_ONCE(state->enabled), payload + 4);
	put_unaligned_le32(READ_ONCE(state->polling_rate), payload + 8);
	put_unaligned_le32(READ_ONCE(state->scale), payload + 12);
	put_unaligned_le32(value, payload + value_offset);
	pr_info_ratelimited("monaco_go_03 sensor config command=%u sensor=%u value=%u offset=%u\n",
		command, sensor, value, value_offset);
	return go03_send_config_payload(command, payload, sizeof(payload));
}

static ssize_t go03_send_polling_config(unsigned int sensor, unsigned int value)
{
	return go03_send_sensor_config(sensor, value, 2, 8);
}

static int go03_send_time_sync(void)
{
	unsigned char payload[16];
	ssize_t ret;
	int error;

	error = bcm477x_sync_ap_time();
	if (error)
		return error;
	put_unaligned_le64(ktime_get_boottime_ns(), payload);
	put_unaligned_le64(ktime_get_real_ns(), payload + 8);
	ret = go03_send_config_payload(3, payload, sizeof(payload));
	if (ret < 0)
		return ret;
	go03_diagnostics.time_syncs++;
	return 0;
}

int bbd_go03_sync_time(void)
{
	int ret;

	mutex_lock(&go03_enable_lock);
	ret = go03_send_time_sync();
	mutex_unlock(&go03_enable_lock);
	return ret;
}

ssize_t bbd_go03_read_time_sync(char *buf)
{
	return sysfs_emit(buf, "%u\n", READ_ONCE(go03_diagnostics.time_syncs) != 0);
}

ssize_t bbd_go03_read_calibration(char *buf)
{
	ssize_t ret;

	mutex_lock(&go03_calibration_lock);
	ret = sysfs_emit(buf, "%u,%d,%d,%d,%d,%d,%d\n",
		go03_calibration[0],
		(s16)get_unaligned_le16(go03_calibration + 2),
		(s16)get_unaligned_le16(go03_calibration + 4),
		(s16)get_unaligned_le16(go03_calibration + 6),
		(s16)get_unaligned_le16(go03_calibration + 8),
		(s16)get_unaligned_le16(go03_calibration + 10),
		(s16)get_unaligned_le16(go03_calibration + 12));
	mutex_unlock(&go03_calibration_lock);
	return ret;
}

int bbd_go03_request_calibration(int request)
{
	unsigned char payload = 1;
	ssize_t ret;
	unsigned char previous_status;
	bool previous_valid;

	/* OEM gsensorCal writes only start a calibration when the value is 1. */
	if (request != 1)
		return 0;
	mutex_lock(&go03_calibration_lock);
	previous_status = go03_calibration[0];
	previous_valid = go03_calibration_valid;
	go03_calibration[0] = 1;
	go03_calibration_valid = false;
	ret = go03_send_config_payload(9, &payload, sizeof(payload));
	if (ret < 0) {
		go03_calibration[0] = previous_status;
		go03_calibration_valid = previous_valid;
	}
	mutex_unlock(&go03_calibration_lock);
	return ret < 0 ? ret : 0;
}

static int go03_cache_calibration(const unsigned char *data, size_t size)
{
	if (size < GO03_CALIBRATION_SIZE)
		return -EINVAL;
	mutex_lock(&go03_calibration_lock);
	if (data[0] == 2) {
		memcpy(go03_calibration, data, GO03_CALIBRATION_SIZE);
		go03_calibration_valid = true;
		go03_diagnostics.calibration_updates++;
	} else {
		go03_calibration[0] = data[0];
	}
	mutex_unlock(&go03_calibration_lock);
	return 0;
}

static void go03_restore_calibration(void)
{
	unsigned char payload[GO03_CALIBRATION_SIZE];
	bool valid;

	mutex_lock(&go03_calibration_lock);
	valid = go03_calibration_valid;
	memcpy(payload, go03_calibration, sizeof(payload));
	mutex_unlock(&go03_calibration_lock);
	if (valid)
		go03_send_config_payload(16, payload, sizeof(payload));
}

void bbd_go03_sensor_ready(void)
{
	if (READ_ONCE(go03_initialized))
		mod_delayed_work(system_wq, &go03_config_work, msecs_to_jiffies(100));
}

static int go03_apply_enabled_sensor(struct go03_sensor_state *state)
{
	ssize_t ret;

	if (state->index == 1) {
		ret = go03_send_time_sync();
		if (ret < 0)
			return ret;
	}
	if (go03_has_polling_rate(state->index) && state->polling_rate > 0) {
		ret = go03_send_polling_config(state->index, state->polling_rate);
		if (ret < 0)
			return ret;
	}
	if (state->index < 2) {
		ret = go03_send_sensor_config(state->index, state->scale, 17, 12);
		if (ret < 0)
			return ret;
	}
	ret = go03_send_sensor_config(state->index, 1, 1, 4);
	return ret < 0 ? ret : 0;
}

static void go03_config_work_fn(struct work_struct *work)
{
	unsigned int i;

	/* Only replay on MCU ready/boot notifications; ordinary writes are immediate. */
	mutex_lock(&go03_enable_lock);
	for (i = 0; i < GO03_SENSOR_COUNT; i++) {
		struct go03_sensor_state *state = &go03_state[i];
		int ret;

		if (!READ_ONCE(state->enabled))
			continue;
		ret = go03_apply_enabled_sensor(state);
		if (ret)
			pr_warn("monaco_go_03 restore sensor=%u failed=%d\n", i, ret);
	}
	go03_restore_calibration();
	mutex_unlock(&go03_enable_lock);
}

static void go03_control_release(struct kobject *kobj)
{
}

static void go03_control_get_ownership(struct kobject *kobj,
		kuid_t *uid, kgid_t *gid)
{
	*uid = GLOBAL_ROOT_UID;
	*gid = make_kgid(&init_user_ns, 1000);
}

static struct kobj_type go03_control_ktype = {
	.release = go03_control_release,
	.sysfs_ops = &kobj_sysfs_ops,
	.get_ownership = go03_control_get_ownership,
};

static ssize_t go03_enable_show(struct kobject *kobj,
		struct kobj_attribute *attr, char *buf)
{
	struct go03_sensor_state *state =
		container_of(kobj, struct go03_sensor_state, control_kobj);

	return sysfs_emit(buf, "%d\n", state->enabled);
}

static ssize_t go03_enable_store(struct kobject *kobj,
		struct kobj_attribute *attr, const char *buf, size_t count)
{
	struct go03_sensor_state *state =
		container_of(kobj, struct go03_sensor_state, control_kobj);
	int enabled, ret;
	bool changed = false;
	bool request_mcu = false;
	bool request_on = false;
	unsigned int enabled_count;
	ssize_t request_ret;

	ret = kstrtoint(buf, 10, &enabled);
	if (ret)
		return ret;
	enabled = !!enabled;

	mutex_lock(&go03_enable_lock);
	if (state->enabled != enabled) {
		changed = true;
		if (enabled) {
			/* Re-send ON for every new client in case lhd opened late. */
			request_mcu = true;
			request_on = true;
			go03_enabled_count++;
		} else {
			if (go03_enabled_count)
				go03_enabled_count--;
			if (!go03_enabled_count)
				request_mcu = true;
		}
		state->enabled = enabled;
	}
	enabled_count = go03_enabled_count;
	if (changed)
		pr_info("monaco_go_03 enable sensor=%u state=%d count=%u request=%s\n",
			state->index, enabled, enabled_count,
			request_mcu ? (request_on ? "on" : "off") : "none");
	if (request_mcu) {
		request_ret = bbd_request_mcu(request_on);
		pr_info("monaco_go_03 MCU request=%s ret=%zd\n",
			request_on ? "on" : "off", request_ret);
	}
	if (changed) {
		if (enabled) {
			ret = go03_apply_enabled_sensor(state);
		} else {
			request_ret = go03_send_sensor_config(state->index,
				0, 1, 4);
			ret = request_ret < 0 ? request_ret : 0;
			pr_info("monaco_go_03 sensor config=disable sensor=%u ret=%zd\n",
				state->index, request_ret);
		}
	}
	if (changed && ret < 0) {
		state->enabled = !enabled;
		if (enabled)
			go03_enabled_count--;
		else
			go03_enabled_count++;
		pr_warn("monaco_go_03 config sensor=%u failed=%d\n", state->index, ret);
	}
	mutex_unlock(&go03_enable_lock);
	return ret < 0 ? ret : (ssize_t)count;
}

static ssize_t go03_polling_rate_show(struct kobject *kobj,
		struct kobj_attribute *attr, char *buf)
{
	struct go03_sensor_state *state =
		container_of(kobj, struct go03_sensor_state, control_kobj);

	return sysfs_emit(buf, "%d\n", state->polling_rate);
}

static ssize_t go03_polling_rate_store(struct kobject *kobj,
		struct kobj_attribute *attr, const char *buf, size_t count)
{
	struct go03_sensor_state *state =
		container_of(kobj, struct go03_sensor_state, control_kobj);
	int value, ret;

	ret = kstrtoint(buf, 10, &value);
	if (ret)
		return ret;
	if (value <= 0)
		return -EINVAL;
	mutex_lock(&go03_enable_lock);
	WRITE_ONCE(state->polling_rate, value);
	ret = go03_send_polling_config(state->index, value);
	mutex_unlock(&go03_enable_lock);
	return ret < 0 ? ret : (ssize_t)count;
}

static ssize_t go03_scale_show(struct kobject *kobj,
		struct kobj_attribute *attr, char *buf)
{
	struct go03_sensor_state *state =
		container_of(kobj, struct go03_sensor_state, control_kobj);

	return sysfs_emit(buf, "%d\n", state->scale);
}

static ssize_t go03_scale_store(struct kobject *kobj,
		struct kobj_attribute *attr, const char *buf, size_t count)
{
	struct go03_sensor_state *state =
		container_of(kobj, struct go03_sensor_state, control_kobj);
	int value, ret;

	ret = kstrtoint(buf, 10, &value);
	if (ret)
		return ret;
	if ((state->index == 0 && (value < 2 || value > 16)) ||
	    (state->index == 1 && (value < 250 || value > 2000)) || state->index > 1)
		return -EINVAL;
	mutex_lock(&go03_enable_lock);
	WRITE_ONCE(state->scale, value);
	ret = go03_send_sensor_config(state->index, value, 17, 12);
	mutex_unlock(&go03_enable_lock);
	return ret < 0 ? ret : (ssize_t)count;
}

static int go03_report_record(unsigned int sensor, unsigned int size,
		const unsigned char *data)
{
	struct input_dev *input;
	unsigned int i, count;

	/* OEM process_sensor_data indexes bbd_sensor_list_dev directly. */
	if (sensor == 27)
		return go03_cache_calibration(data, size);
	if (sensor >= GO03_SENSOR_COUNT ||
	    (size != GO03_SENSOR_RECORD_SIZE && size != GO03_SENSOR_NAMED_RECORD_SIZE))
		return -EINVAL;
	count = get_unaligned_le32(data + GO03_SENSOR_COUNT_OFFSET);
	if (count > GO03_SENSOR_VALUE_COUNT)
		return -EINVAL;
	input = READ_ONCE(go03_state[sensor].input);
	if (!input)
		return -ENODEV;
	go03_diagnostics.records[sensor]++;
	pr_info_ratelimited("monaco_go_03 report sensor=%u count=%u timestamp=%u:%u\n",
		sensor, count,
		get_unaligned_le32(data + GO03_SENSOR_TIME_HI_OFFSET),
		get_unaligned_le32(data + GO03_SENSOR_TIME_LO_OFFSET));
	input_event(input, EV_MSC, MSC_PULSELED, count);
	for (i = 0; i < count; i++)
		input_event(input, EV_MSC, MSC_SERIAL,
			get_unaligned_le32(data + sizeof(u32) * (i + 1)));
	input_event(input, EV_MSC, MSC_RAW, data[GO03_SENSOR_ACCURACY_OFFSET]);
	input_event(input, EV_MSC, MSC_SCAN,
		get_unaligned_le32(data + GO03_SENSOR_TIME_HI_OFFSET));
	input_event(input, EV_MSC, MSC_MAX,
		get_unaligned_le32(data + GO03_SENSOR_TIME_LO_OFFSET));
	input_sync(input);
	return 0;
}

static int go03_dispatch_package(const unsigned char *data, size_t size)
{
	size_t offset = 0;
	unsigned int payload_size;

	/* Eight-byte module header, payload, reserved u16 and 0xeeee footer. */
	if (size < 12 || data[0] != 0xfe)
		return -EINVAL;
	payload_size = get_unaligned_le16(data + 6);
	if (payload_size != size - 12 ||
	    get_unaligned_le16(data + 10 + payload_size) != 0xeeee)
		return -EINVAL;
	go03_diagnostics.messages++;
	go03_diagnostics.modules[data[1]]++;
	/* Control replies and MCU text logs are not sensor input records. */
	if (data[1] != 0x11) {
		if (data[2] >= 1 && data[2] <= 7)
			return bbd_go03_module_receive(data[2] - 1, data, size);
		return 0;
	}
	if (data[2] != 0x02 && data[2] != 0x06)
		return 0;
	/* Opcode 6 record 21 carries MCU boot state, not pressure samples. */
	if (data[2] == 0x06) {
		const unsigned char *records = data + 8;

		while (offset < payload_size) {
			unsigned int first, second;
			size_t bytes;

			if (payload_size - offset < 4)
				return -EINVAL;
			/* Size times repeat is invariant under the two known header layouts. */
			first = records[offset + 1];
			second = get_unaligned_le16(records + offset + 2);
			if (records[offset] == 19 && !second) {
				bytes = 0;
			} else {
				if (!first && !second)
					return -EINVAL;
				bytes = (size_t)max(first, 1U) * max(second, 1U);
			}
			if (bytes > payload_size - offset - 4)
				return -EINVAL;
			if (records[offset] == 21 && bytes && records[offset + 4] == 1) {
				go03_diagnostics.mcu_boots++;
				bbd_go03_sensor_ready();
			}
			if (records[offset] == 19)
				WRITE_ONCE(go03_adsp_stage, 1);
			offset += 4 + bytes;
		}
		return 0;
	}
	data += 8;
	size = payload_size;

	while (offset < size) {
		unsigned int sensor, repeat;
		unsigned int record_size;
		size_t i;
		int ret;

		if (size - offset < 4)
			return -EINVAL;
		sensor = data[offset];
		/* Current MCU: id/u8 size/u16 repeat; older OEM: id/u8 repeat/u16 size. */
		if (data[offset + 1] == GO03_SENSOR_NAMED_RECORD_SIZE ||
		    data[offset + 1] == GO03_SENSOR_RECORD_SIZE ||
		    (sensor == 27 && data[offset + 1] == GO03_CALIBRATION_SIZE)) {
			record_size = data[offset + 1];
			repeat = get_unaligned_le16(data + offset + 2);
		} else {
			repeat = data[offset + 1];
			record_size = get_unaligned_le16(data + offset + 2);
		}
		if (!repeat)
			repeat = 1;
		offset += 4;
		if (!record_size || record_size > size - offset ||
		    (size_t)repeat > (size - offset) / max(record_size, 1U))
			return -EINVAL;

		if (sensor >= GO03_SENSOR_COUNT && sensor != 27)
			return -EINVAL;
		for (i = 0; i < repeat; i++) {
			ret = go03_report_record(sensor, record_size, data + offset);
			if (ret)
				return ret;
			offset += record_size;
		}
	}

	return 0;
}

static int go03_process_packet(const unsigned char *data, size_t size)
{
	if (size < 3 || data[0] != 0xaa)
		return -EINVAL;
	if (data[1] == 0)
		return 0;
	if (!data[2] || data[2] > data[1])
		return -EINVAL;
	if (data[2] == 1) {
		go03_packet_len = 0;
		go03_packet_chunks = data[1];
		go03_packet_seq = 0;
	}
	if (data[1] != go03_packet_chunks || data[2] != go03_packet_seq + 1) {
		go03_packet_len = 0;
		go03_packet_chunks = 0;
		return -EINVAL;
	}

	if (size - 3 > sizeof(go03_packet) - go03_packet_len) {
		go03_packet_len = 0;
		return -EMSGSIZE;
	}
	memcpy(go03_packet + go03_packet_len, data + 3, size - 3);
	go03_packet_len += size - 3;
	go03_packet_seq = data[2];
	if (data[1] != data[2])
		return 0;

	size = go03_packet_len;
	go03_packet_len = 0;
	go03_packet_chunks = 0;
	return go03_dispatch_package(go03_packet, size);
}

ssize_t bbd_go03_sensor_write(const unsigned char *buf, size_t size)
{
	int ret;

	if (!buf || !size)
		return -EINVAL;
	pr_info_ratelimited("monaco_go_03 sensor rx size=%zu head=%02x %02x %02x %02x %02x %02x %02x %02x\n",
		size, size > 0 ? buf[0] : 0, size > 1 ? buf[1] : 0,
		size > 2 ? buf[2] : 0, size > 3 ? buf[3] : 0,
		size > 4 ? buf[4] : 0, size > 5 ? buf[5] : 0,
		size > 6 ? buf[6] : 0, size > 7 ? buf[7] : 0);
	if (size >= 3 && size <= 256 && buf[0] == 0xaa)
		print_hex_dump(KERN_INFO, "monaco_go_03 sensor packet: ",
			DUMP_PREFIX_NONE, 16, 1, buf, size, false);
	mutex_lock(&go03_packet_lock);
	go03_diagnostics.rx_packets++;
	if (go03_capture_enabled && !go03_capture_full) {
		if (sizeof(go03_capture) - go03_capture_len >= sizeof(u32) &&
		    size <= sizeof(go03_capture) - go03_capture_len - sizeof(u32)) {
			put_unaligned_le32(size, go03_capture + go03_capture_len);
			go03_capture_len += sizeof(u32);
			memcpy(go03_capture + go03_capture_len, buf, size);
			go03_capture_len += size;
		} else {
			go03_capture_full = true;
		}
	}
	ret = go03_process_packet(buf, size);
	if (ret) {
		go03_diagnostics.rejected++;
		go03_diagnostics.last_error = ret;
		go03_diagnostics.last_size = size;
	}
	mutex_unlock(&go03_packet_lock);
	if (ret)
		pr_debug_ratelimited("monaco_go_03 sensor packet rejected: %d size=%zu head=%02x %02x %02x %02x %02x %02x %02x %02x\n",
			ret, size, size > 0 ? buf[0] : 0, size > 1 ? buf[1] : 0,
			size > 2 ? buf[2] : 0, size > 3 ? buf[3] : 0,
			size > 4 ? buf[4] : 0, size > 5 ? buf[5] : 0,
			size > 6 ? buf[6] : 0, size > 7 ? buf[7] : 0);
	return size;
}

int bbd_go03_sensor_init(void)
{
	unsigned int i;
	int ret;

	INIT_DELAYED_WORK(&go03_config_work, go03_config_work_fn);
	for (i = 0; i < GO03_SENSOR_COUNT; i++) {
		struct go03_sensor_state *state = &go03_state[i];
		struct input_dev *input;

		state->index = i;
		state->polling_rate = i < 2 ? 1000 : 0;
		state->scale = (i == 0) ? 8 : (i == 1 ? 1000 : 0);
		input = input_allocate_device();
		if (!input) {
			ret = -ENOMEM;
			goto err_unregister;
		}
		state->input = input;
		input->name = go03_sensors[i].name;
		input->hint_events_per_packet = GO03_SENSOR_VALUE_COUNT + 5;
		input_set_drvdata(input, state);
		input_set_capability(input, EV_MSC, MSC_SERIAL);
		input_set_capability(input, EV_MSC, MSC_PULSELED);
		input_set_capability(input, EV_MSC, MSC_RAW);
		input_set_capability(input, EV_MSC, MSC_SCAN);
		input_set_capability(input, EV_MSC, MSC_MAX);

		state->attr_enable.attr.name = "enable";
		state->attr_enable.attr.mode = 0664;
		state->attr_enable.show = go03_enable_show;
		state->attr_enable.store = go03_enable_store;
		state->attr_polling_rate.attr.name = "polling_rate";
		state->attr_polling_rate.attr.mode = 0664;
		state->attr_polling_rate.show = go03_polling_rate_show;
		state->attr_polling_rate.store = go03_polling_rate_store;
		state->attr_scale.attr.name = "scale";
		state->attr_scale.attr.mode = 0664;
		state->attr_scale.show = go03_scale_show;
		state->attr_scale.store = go03_scale_store;
		state->attrs[0] = &state->attr_enable.attr;
		state->attrs[1] = go03_has_polling_rate(i) ? &state->attr_polling_rate.attr : NULL;
		state->attrs[2] = i < 2 ? &state->attr_scale.attr : NULL;
		state->attrs[3] = NULL;
		state->group.name = go03_sensors[i].group;
		state->group.attrs = state->attrs;

		ret = input_register_device(input);
		if (ret) {
			input_free_device(input);
			state->input = NULL;
			goto err_unregister;
		}
		kobject_init(&state->control_kobj, &go03_control_ktype);
		ret = kobject_add(&state->control_kobj, &input->dev.kobj, "%s",
			go03_sensors[i].group);
		if (ret) {
			kobject_put(&state->control_kobj);
			input_unregister_device(input);
			state->input = NULL;
			goto err_unregister;
		}
		state->group.name = NULL;
		ret = sysfs_create_group(&state->control_kobj, &state->group);
		if (ret) {
			kobject_del(&state->control_kobj);
			kobject_put(&state->control_kobj);
			input_unregister_device(input);
			state->input = NULL;
			goto err_unregister;
		}
		state->control_added = true;
	}

	go03_debugfs = debugfs_create_dir("bbd_go03", NULL);
	debugfs_create_file("stats", 0400, go03_debugfs, NULL, &go03_stats_fops);
	debugfs_create_file("capture", 0600, go03_debugfs, NULL, &go03_capture_fops);
	WRITE_ONCE(go03_initialized, true);
	return 0;

err_unregister:
	while (i--) {
		struct go03_sensor_state *state = &go03_state[i];

		if (state->control_added) {
			sysfs_remove_group(&state->control_kobj, &state->group);
			kobject_del(&state->control_kobj);
			kobject_put(&state->control_kobj);
			state->control_added = false;
		}
		if (state->input) {
			input_unregister_device(state->input);
			state->input = NULL;
		}
	}
	return ret;
}

void bbd_go03_sensor_exit(void)
{
	int i;

	WRITE_ONCE(go03_initialized, false);
	debugfs_remove_recursive(go03_debugfs);
	cancel_delayed_work_sync(&go03_config_work);
	for (i = GO03_SENSOR_COUNT - 1; i >= 0; i--) {
		struct go03_sensor_state *state = &go03_state[i];

		if (!state->input)
			continue;
		if (state->control_added) {
			sysfs_remove_group(&state->control_kobj, &state->group);
			kobject_del(&state->control_kobj);
			kobject_put(&state->control_kobj);
			state->control_added = false;
		}
		input_unregister_device(state->input);
		state->input = NULL;
	}
}
