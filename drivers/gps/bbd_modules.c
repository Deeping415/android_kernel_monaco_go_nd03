// SPDX-License-Identifier: GPL-2.0
#include <linux/cdev.h>
#include <linux/debugfs.h>
#include <linux/fs.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/poll.h>
#include <linux/seq_file.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#include <asm/unaligned.h>

#include "bbd.h"

#define GO03_MODULE_MAJOR 222
#define GO03_MODULE_COUNT 7
#define GO03_MODULE_CHUNK 815
#define GO03_MODULE_FRAME_SIZE (GO03_MODULE_CHUNK + 5)
#define GO03_MODULE_BUFFER_SIZE 65536
#define GO03_MODULE_LEGACY_READ_HINT 64

static const char * const go03_module_names[GO03_MODULE_COUNT] = {
	"MODULE_GPS", "MODULE_SEN", "MODULE_SPH", "MODULE_SMT",
	"MODULE_TES", "MODULE_UTI", "MODULE_FPD",
};

static struct cdev go03_module_cdev[GO03_MODULE_COUNT];
static struct class *go03_module_class;
static dev_t go03_module_devno = MKDEV(GO03_MODULE_MAJOR, 0);
static DEFINE_MUTEX(go03_module_lock);
static struct {
	unsigned char *buffer;
	size_t read_pos;
	size_t write_pos;
	wait_queue_head_t wait;
	bool busy;
	unsigned long received;
	unsigned long reads;
	unsigned long legacy_reads;
	unsigned long dropped;
} go03_module_state[GO03_MODULE_COUNT];
static bool go03_modules_ready;
static struct dentry *go03_module_debugfs;

int bbd_go03_module_receive(unsigned int minor, const unsigned char *buf, size_t size)
{
	int ret = 0;
	size_t remaining;

	if (!READ_ONCE(go03_modules_ready))
		return -ENODEV;
	if (minor >= GO03_MODULE_COUNT || !buf || size < 12 ||
	    size > GO03_MODULE_BUFFER_SIZE || buf[0] != 0xfe || buf[2] != minor + 1 ||
	    (size_t)get_unaligned_le16(buf + 6) + 12 != size ||
	    get_unaligned_le16(buf + size - 2) != 0xeeee)
		return -EINVAL;
	mutex_lock(&go03_module_lock);
	if (!go03_modules_ready) {
		ret = -ENODEV;
		goto unlock;
	}
	remaining = go03_module_state[minor].write_pos - go03_module_state[minor].read_pos;
	if (size > GO03_MODULE_BUFFER_SIZE - remaining) {
		go03_module_state[minor].dropped++;
		ret = -ENOSPC;
		goto unlock;
	}
	if (size > GO03_MODULE_BUFFER_SIZE - go03_module_state[minor].write_pos) {
		memmove(go03_module_state[minor].buffer,
			go03_module_state[minor].buffer + go03_module_state[minor].read_pos, remaining);
		go03_module_state[minor].read_pos = 0;
		go03_module_state[minor].write_pos = remaining;
	}
	memcpy(go03_module_state[minor].buffer + go03_module_state[minor].write_pos, buf, size);
	go03_module_state[minor].write_pos += size;
	go03_module_state[minor].received++;
	wake_up_interruptible(&go03_module_state[minor].wait);
unlock:
	mutex_unlock(&go03_module_lock);
	return ret;
}

int bbd_go03_module_ready(void)
{
	static const unsigned char packet[] = {
		0xfe, 0x12, 0x06, 0x01, 0x00, 0x00, 0x05, 0x00,
		0x13, 0x01, 0x01, 0x00, 0x01, 0x00, 0x00, 0xee, 0xee,
	};

	return bbd_go03_module_receive(5, packet, sizeof(packet));
}

static int go03_module_open(struct inode *inode, struct file *file)
{
	unsigned int minor = iminor(inode);

	if (minor >= GO03_MODULE_COUNT)
		return -ENODEV;
	mutex_lock(&go03_module_lock);
	if (!go03_modules_ready) {
		mutex_unlock(&go03_module_lock);
		return -ENODEV;
	}
	if (go03_module_state[minor].busy) {
		mutex_unlock(&go03_module_lock);
		return -EBUSY;
	}
	go03_module_state[minor].busy = true;
	file->private_data = (void *)(unsigned long)minor;
	mutex_unlock(&go03_module_lock);
	return 0;
}

static ssize_t go03_module_read(struct file *file, char __user *buf,
		 size_t count, loff_t *pos)
{
	unsigned int minor = (unsigned long)file->private_data;
	const unsigned char *packet;
	size_t size, available;
	ssize_t ret = 0;

	if (minor >= GO03_MODULE_COUNT)
		return -ENODEV;
	if (!count)
		return 0;
	mutex_lock(&go03_module_lock);
	if (!go03_modules_ready) {
		ret = -ENODEV;
		goto unlock;
	}
	available = go03_module_state[minor].write_pos - go03_module_state[minor].read_pos;
	if (!available)
		goto unlock;
	packet = go03_module_state[minor].buffer + go03_module_state[minor].read_pos;
	if (available < 12 || packet[0] != 0xfe) {
		ret = -EIO;
		goto unlock;
	}
	size = get_unaligned_le16(packet + 6) + 12;
	if (size > available) {
		ret = -EIO;
		goto unlock;
	}
	/* OEM reads return a complete module frame, with no AA transport header. */
	if (size > count && count != GO03_MODULE_LEGACY_READ_HINT) {
		ret = -EMSGSIZE;
		goto unlock;
	}
	if (copy_to_user(buf, packet, size)) {
		ret = -EFAULT;
		goto unlock;
	}
	go03_module_state[minor].read_pos += size;
	if (go03_module_state[minor].read_pos == go03_module_state[minor].write_pos) {
		go03_module_state[minor].read_pos = 0;
		go03_module_state[minor].write_pos = 0;
	}
	go03_module_state[minor].reads++;
	if (count == GO03_MODULE_LEGACY_READ_HINT)
		go03_module_state[minor].legacy_reads++;
	ret = size;
unlock:
	mutex_unlock(&go03_module_lock);
	return ret;
}

static int go03_module_release(struct inode *inode, struct file *file)
{
	unsigned int minor = (unsigned long)file->private_data;

	if (minor >= GO03_MODULE_COUNT)
		return -ENODEV;
	mutex_lock(&go03_module_lock);
	go03_module_state[minor].busy = false;
	mutex_unlock(&go03_module_lock);
	return 0;
}

static ssize_t go03_module_write(struct file *file, const char __user *buf,
		 size_t count, loff_t *pos)
{
	unsigned int minor = (unsigned long)file->private_data;
	unsigned char frame[GO03_MODULE_FRAME_SIZE];
	unsigned char head[8] = { 0 };
	unsigned int chunks, seq;
	size_t offset = 0;

	if (minor >= GO03_MODULE_COUNT)
		return -ENODEV;
	if (!count)
		return -EMSGSIZE;
	chunks = DIV_ROUND_UP(count, GO03_MODULE_CHUNK);
	if (chunks > 255)
		return -EMSGSIZE;
	if (copy_from_user(head, buf, min_t(size_t, count, sizeof(head))))
		return -EFAULT;
	pr_info_ratelimited("monaco_go_03 module minor=%u write=%zu head=%02x %02x %02x %02x %02x %02x %02x %02x\n",
		minor, count, head[0], head[1], head[2], head[3], head[4], head[5],
		head[6], head[7]);

	mutex_lock(&go03_module_lock);
	if (!go03_modules_ready) {
		mutex_unlock(&go03_module_lock);
		return -ENODEV;
	}
	for (seq = 1; seq <= chunks; seq++) {
		size_t part = min_t(size_t, GO03_MODULE_CHUNK, count - offset);
		unsigned short frame_len = part + 3;
		ssize_t ret;

		put_unaligned_le16(frame_len, frame);
		frame[2] = 0xaa;
		frame[3] = chunks;
		frame[4] = seq;
		if (copy_from_user(frame + 5, buf + offset, part)) {
			mutex_unlock(&go03_module_lock);
			return -EFAULT;
		}
		ret = bbd_on_read(BBD_MINOR_SENSOR, frame, part + 5);
		if (ret != (ssize_t)(part + 5)) {
			mutex_unlock(&go03_module_lock);
			return ret < 0 ? ret : -ENOSPC;
		}
		offset += part;
	}
	mutex_unlock(&go03_module_lock);
	return count;
}

static unsigned int go03_module_poll(struct file *file, poll_table *wait)
{
	unsigned int minor = (unsigned long)file->private_data;
	unsigned int events;

	if (minor >= GO03_MODULE_COUNT)
		return POLLERR;
	poll_wait(file, &go03_module_state[minor].wait, wait);
	mutex_lock(&go03_module_lock);
	events = !go03_modules_ready ? POLLERR :
		(go03_module_state[minor].read_pos != go03_module_state[minor].write_pos ? POLLIN : 0);
	mutex_unlock(&go03_module_lock);
	return events;
}

static int go03_module_stats_show(struct seq_file *s, void *unused)
{
	unsigned int i;

	mutex_lock(&go03_module_lock);
	for (i = 0; i < GO03_MODULE_COUNT; i++)
		seq_printf(s, "minor=%u name=%s busy=%u received=%lu reads=%lu legacy_reads=%lu dropped=%lu pending=%zu\n",
			i, go03_module_names[i], go03_module_state[i].busy,
			go03_module_state[i].received, go03_module_state[i].reads,
			go03_module_state[i].legacy_reads,
			go03_module_state[i].dropped,
			go03_module_state[i].write_pos - go03_module_state[i].read_pos);
	mutex_unlock(&go03_module_lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(go03_module_stats);

static const struct file_operations go03_module_fops = {
	.owner = THIS_MODULE,
	.open = go03_module_open,
	.release = go03_module_release,
	.read = go03_module_read,
	.write = go03_module_write,
	.poll = go03_module_poll,
};

static int __init go03_modules_init(void)
{
	unsigned int i;
	unsigned int allocated = 0;
	int ret;

	for (i = 0; i < GO03_MODULE_COUNT; i++) {
		go03_module_state[i].buffer = vzalloc(GO03_MODULE_BUFFER_SIZE);
		if (!go03_module_state[i].buffer) {
			ret = -ENOMEM;
			goto free_buffers;
		}
		allocated++;
		init_waitqueue_head(&go03_module_state[i].wait);
	}
	ret = register_chrdev_region(go03_module_devno, GO03_MODULE_COUNT,
			"go03_modules");
	if (ret)
		goto free_buffers;

	go03_module_class = class_create(THIS_MODULE, "go03_modules");
	if (IS_ERR(go03_module_class)) {
		ret = PTR_ERR(go03_module_class);
		go03_module_class = NULL;
		unregister_chrdev_region(go03_module_devno, GO03_MODULE_COUNT);
		goto free_buffers;
	}

	for (i = 0; i < GO03_MODULE_COUNT; i++) {
		dev_t devno = MKDEV(GO03_MODULE_MAJOR, i);

		cdev_init(&go03_module_cdev[i], &go03_module_fops);
		go03_module_cdev[i].owner = THIS_MODULE;
		ret = cdev_add(&go03_module_cdev[i], devno, 1);
		if (ret)
			goto err;
		if (IS_ERR(device_create(go03_module_class, NULL, devno, NULL,
				"%s", go03_module_names[i]))) {
			ret = -EINVAL;
			cdev_del(&go03_module_cdev[i]);
			goto err;
		}
	}

	mutex_lock(&go03_module_lock);
	WRITE_ONCE(go03_modules_ready, true);
	mutex_unlock(&go03_module_lock);
	go03_module_debugfs = debugfs_create_dir("bbd_go03_modules", NULL);
	debugfs_create_file("stats", 0400, go03_module_debugfs, NULL, &go03_module_stats_fops);
	return 0;

err:
	while (i--) {
		device_destroy(go03_module_class, MKDEV(GO03_MODULE_MAJOR, i));
		cdev_del(&go03_module_cdev[i]);
	}
	class_destroy(go03_module_class);
	go03_module_class = NULL;
	unregister_chrdev_region(go03_module_devno, GO03_MODULE_COUNT);
free_buffers:
	while (allocated--)
		vfree(go03_module_state[allocated].buffer);
	return ret;
}

static void __exit go03_modules_exit(void)
{
	unsigned int i;

	mutex_lock(&go03_module_lock);
	WRITE_ONCE(go03_modules_ready, false);
	mutex_unlock(&go03_module_lock);
	debugfs_remove_recursive(go03_module_debugfs);
	for (i = 0; i < GO03_MODULE_COUNT; i++) {
		device_destroy(go03_module_class, MKDEV(GO03_MODULE_MAJOR, i));
		cdev_del(&go03_module_cdev[i]);
		vfree(go03_module_state[i].buffer);
	}
	class_destroy(go03_module_class);
	unregister_chrdev_region(go03_module_devno, GO03_MODULE_COUNT);
}

module_init(go03_modules_init);
module_exit(go03_modules_exit);
MODULE_LICENSE("GPL");
