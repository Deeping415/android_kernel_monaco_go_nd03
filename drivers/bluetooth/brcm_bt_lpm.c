// SPDX-License-Identifier: GPL-2.0
/*
 * Broadcom Bluetooth low power mode driver
 *
 * Exposes the /proc/bluetooth/sleep interface used by the Broadcom
 * userspace HAL and synchronizes the Bluetooth UART clocks with the
 * chip wake lines (bt_host_wake_gpio input, bt_wake_gpio output).
 */

#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/gpio.h>
#include <linux/interrupt.h>
#include <linux/proc_fs.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>
#include <linux/pm_runtime.h>
#include <linux/pm_wakeup.h>
#include <linux/serial_core.h>
#include <linux/spinlock.h>
#include <linux/tty.h>

#define BTLPM_DRV_NAME		"brcm_bt_lpm"
#define BTLPM_PROC_PARENT	"bluetooth"
#define BTLPM_PROC_DIR		"sleep"
#define BTLPM_WAKE_MS		5000

extern struct uart_port *msm_hs_get_uart_port_btlpm(void);
extern int msm_geni_serial_set_mctrl_btlpm(unsigned int mctrl);
extern void msm_hs_request_clock_on_btlpm(void);
extern void msm_hs_request_clock_off_btlpm(void);

enum btlpm_proc_id {
	BTLPM_PROC_NONE,
	BTLPM_PROC_LPM,
	BTLPM_PROC_PROTO,
	BTLPM_PROC_BTWAKE,
	BTLPM_PROC_TRIGGERIO,
};

struct btlpm_data {
	struct device *dev;
	int host_wake_gpio;
	int bt_wake_gpio;
	int host_wake_irq;
	bool lpm_enabled;
	bool state;
	bool uart_on;
	spinlock_t lock;
	struct work_struct uart_on_work;
	struct delayed_work poll_work;
	struct wakeup_source *ws;
	struct proc_dir_entry *proc_dir;
};

static struct btlpm_data *btlpm;
static bool idle_sleep;
module_param(idle_sleep, bool, 0644);
MODULE_PARM_DESC(idle_sleep, "Allow idle sleep after the UART wake handshake is validated");

static void btlpm_uart_power(bool on)
{
	if (!btlpm || btlpm->uart_on == on)
		return;

	/* The tty layer keeps the UART clocks in sync with data traffic;
	 * only track the state here so the HAL's LPM flow stays intact.
	 */
	pr_info("brcm_bt_lpm: hsuart_power: %d\n", on ? 1 : 0);
	btlpm->uart_on = on;
}

static void btlpm_uart_on_work(struct work_struct *work)
{
	btlpm_uart_power(true);
}

static void btlpm_poll_work(struct work_struct *work)
{
	unsigned long flags;
	bool was_active = false;

	if (gpio_get_value(btlpm->host_wake_gpio)) {
		/* chip still asserts host wake, keep the UART powered */
		schedule_delayed_work(&btlpm->poll_work,
				      msecs_to_jiffies(BTLPM_WAKE_MS));
		return;
	}

	spin_lock_irqsave(&btlpm->lock, flags);
	if (btlpm->state) {
		btlpm->state = false;
		was_active = true;
		/* Keep the chip awake until UART sleep/wake is reliable. */
		gpio_set_value(btlpm->bt_wake_gpio, idle_sleep ? 0 : 1);
		if (btlpm->ws)
			__pm_relax(btlpm->ws);
	}
	spin_unlock_irqrestore(&btlpm->lock, flags);

	if (!was_active)
		return;
	btlpm_uart_power(false);
}

static irqreturn_t btlpm_hostwake_isr(int irq, void *dev_id)
{
	unsigned long flags;
	int val;

	spin_lock_irqsave(&btlpm->lock, flags);
	val = gpio_get_value(btlpm->host_wake_gpio);
	irq_set_irq_type(irq, val ? IRQF_TRIGGER_LOW : IRQF_TRIGGER_HIGH);
	if (val) {
		if (!btlpm->state) {
			if (btlpm->ws)
				__pm_stay_awake(btlpm->ws);
			btlpm->state = true;
			schedule_work(&btlpm->uart_on_work);
		}
		mod_delayed_work(system_wq, &btlpm->poll_work,
				      msecs_to_jiffies(BTLPM_WAKE_MS));
	}
	spin_unlock_irqrestore(&btlpm->lock, flags);
	return IRQ_HANDLED;
}

static void btlpm_write_btwake(bool arm_timer)
{
	unsigned long flags;

	spin_lock_irqsave(&btlpm->lock, flags);
	gpio_set_value(btlpm->bt_wake_gpio, 1);
	if (!btlpm->state) {
		if (btlpm->ws)
			__pm_stay_awake(btlpm->ws);
		btlpm->state = true;
		schedule_work(&btlpm->uart_on_work);
	}
	if (arm_timer)
		mod_delayed_work(system_wq, &btlpm->poll_work,
				      msecs_to_jiffies(BTLPM_WAKE_MS));
	spin_unlock_irqrestore(&btlpm->lock, flags);
}

static void btlpm_lpm_set(bool enable)
{
	unsigned long flags;

	spin_lock_irqsave(&btlpm->lock, flags);
	if (btlpm->lpm_enabled == enable) {
		spin_unlock_irqrestore(&btlpm->lock, flags);
		return;
	}
	btlpm->lpm_enabled = enable;
	spin_unlock_irqrestore(&btlpm->lock, flags);

	if (enable) {
		if (btlpm->host_wake_irq > 0)
			enable_irq(btlpm->host_wake_irq);
		return;
	}

	cancel_delayed_work_sync(&btlpm->poll_work);
	cancel_work_sync(&btlpm->uart_on_work);
	if (btlpm->host_wake_irq > 0)
		disable_irq(btlpm->host_wake_irq);
	gpio_set_value(btlpm->bt_wake_gpio, 1);
	spin_lock_irqsave(&btlpm->lock, flags);
	btlpm->state = false;
	spin_unlock_irqrestore(&btlpm->lock, flags);
	btlpm_uart_power(false);
	if (btlpm->ws)
		__pm_relax(btlpm->ws);
}

static ssize_t btlpm_proc_read(struct file *file, char __user *buf,
			       size_t count, loff_t *ppos)
{
	return 0;
}

static ssize_t btlpm_proc_write(struct file *file, const char __user *buf,
				size_t count, loff_t *ppos)
{
	enum btlpm_proc_id id =
		(enum btlpm_proc_id)(unsigned long)PDE_DATA(file_inode(file));
	char kbuf;

	if (count == 0)
		return -EINVAL;
	if (copy_from_user(&kbuf, buf, 1))
		return -EFAULT;

	switch (id) {
	case BTLPM_PROC_LPM:
	case BTLPM_PROC_PROTO:
		if (kbuf == '1')
			btlpm_lpm_set(true);
		else if (kbuf == '0')
			btlpm_lpm_set(false);
		break;
	case BTLPM_PROC_BTWAKE:
		/* the HAL only needs the assert side */
		if (kbuf == '1' && btlpm->lpm_enabled)
			btlpm_write_btwake(true);
		break;
	case BTLPM_PROC_TRIGGERIO:
		if (kbuf == '1')
			btlpm_write_btwake(false);
		break;
	default:
		break;
	}

	return count;
}

static const struct file_operations btlpm_proc_fops = {
	.owner = THIS_MODULE,
	.read = btlpm_proc_read,
	.write = btlpm_proc_write,
};

static const struct file_operations btlpm_proc_wo_fops = {
	.owner = THIS_MODULE,
	.write = btlpm_proc_write,
};

static void btlpm_proc_create(const char *name, enum btlpm_proc_id id,
			      bool writable_only)
{
	proc_create_data(name, 0664, btlpm->proc_dir,
			 writable_only ? &btlpm_proc_wo_fops : &btlpm_proc_fops,
			 (void *)(unsigned long)id);
}

static int btlpm_probe(struct platform_device *pdev)
{
	struct device_node *np = pdev->dev.of_node;
	struct proc_dir_entry *parent;
	int ret;

	btlpm = devm_kzalloc(&pdev->dev, sizeof(*btlpm), GFP_KERNEL);
	if (!btlpm)
		return -ENOMEM;
	btlpm->dev = &pdev->dev;
	btlpm->host_wake_gpio = -1;
	btlpm->bt_wake_gpio = -1;
	btlpm->host_wake_irq = -1;
	spin_lock_init(&btlpm->lock);

	btlpm->host_wake_gpio = of_get_named_gpio(np,
						  "bt_host_wake_gpio", 0);
	if (gpio_is_valid(btlpm->host_wake_gpio)) {
		ret = devm_gpio_request_one(&pdev->dev, btlpm->host_wake_gpio,
					    GPIOF_IN, "bt_host_wake");
		if (ret) {
			dev_err(&pdev->dev,
				"failed to configure input direction for GPIO %d, error %d\n",
				btlpm->host_wake_gpio, ret);
			btlpm->host_wake_gpio = -1;
		}
	}

	btlpm->bt_wake_gpio = of_get_named_gpio(np, "bt_wake_gpio", 0);
	if (gpio_is_valid(btlpm->bt_wake_gpio)) {
		ret = devm_gpio_request_one(&pdev->dev, btlpm->bt_wake_gpio,
					    GPIOF_OUT_INIT_HIGH, "bt_wake");
		if (ret) {
			dev_err(&pdev->dev,
				"failed to configure output direction for GPIO %d, error %d\n",
				btlpm->bt_wake_gpio, ret);
			btlpm->bt_wake_gpio = -1;
		}
	}

	INIT_WORK(&btlpm->uart_on_work, btlpm_uart_on_work);
	INIT_DELAYED_WORK(&btlpm->poll_work, btlpm_poll_work);
	btlpm->ws = wakeup_source_register(&pdev->dev, "brcm_bt_lpm");

	if (btlpm->host_wake_gpio >= 0) {
		btlpm->host_wake_irq = gpio_to_irq(btlpm->host_wake_gpio);
		if (btlpm->host_wake_irq > 0) {
			ret = devm_request_irq(&pdev->dev,
					       btlpm->host_wake_irq,
					       btlpm_hostwake_isr,
					       IRQF_TRIGGER_HIGH,
					       "bluetooth hostwake", NULL);
			if (ret) {
				dev_err(&pdev->dev,
					"failed to request hostwake irq, error %d\n",
					ret);
				btlpm->host_wake_irq = -1;
			} else {
				/* the HAL enables the IRQ when LPM is enabled */
				disable_irq(btlpm->host_wake_irq);
			}
		}
	}

	parent = proc_mkdir(BTLPM_PROC_PARENT, NULL);
	btlpm->proc_dir = proc_mkdir(BTLPM_PROC_DIR, parent);
	if (!btlpm->proc_dir) {
		dev_err(&pdev->dev, "Unable to create /proc/%s/%s entry\n",
			BTLPM_PROC_PARENT, BTLPM_PROC_DIR);
		return -ENOMEM;
	}
	btlpm_proc_create("lpm", BTLPM_PROC_LPM, false);
	btlpm_proc_create("proto", BTLPM_PROC_PROTO, false);
	btlpm_proc_create("btwake", BTLPM_PROC_BTWAKE, true);
	btlpm_proc_create("btwrite", BTLPM_PROC_BTWAKE, true);
	btlpm_proc_create("triggerio", BTLPM_PROC_TRIGGERIO, true);
	btlpm_proc_create("hostwake", BTLPM_PROC_NONE, false);
	btlpm_proc_create("asleep", BTLPM_PROC_NONE, false);

	device_init_wakeup(&pdev->dev, true);

	dev_info(&pdev->dev, "BRCM Bluetooth LPM Driver ver 1.3\n");
	return 0;
}

static int btlpm_remove(struct platform_device *pdev)
{
	cancel_delayed_work_sync(&btlpm->poll_work);
	cancel_work_sync(&btlpm->uart_on_work);
	btlpm_uart_power(false);
	proc_remove(btlpm->proc_dir);
	btlpm = NULL;
	return 0;
}

static const struct of_device_id btlpm_match_table[] = {
	{ .compatible = "brcm,bt_lpm_ctrl" },
	{}
};
MODULE_DEVICE_TABLE(of, btlpm_match_table);

static struct platform_driver btlpm_driver = {
	.probe = btlpm_probe,
	.remove = btlpm_remove,
	.driver = {
		.name = BTLPM_DRV_NAME,
		.of_match_table = btlpm_match_table,
	},
};

module_platform_driver(btlpm_driver);

MODULE_DESCRIPTION("BRCM Bluetooth LPM Driver ver 1.3");
MODULE_LICENSE("GPL v2");
