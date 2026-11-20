// SPDX-License-Identifier: GPL-2.0
/*
 * Hall sensor driver
 *
 * Reports the hall switch state through an input device and a proc
 * file, and notifies userspace with a HALL_MSG uevent on changes.
 */

#include <linux/module.h>
#include <linux/init.h>
#include <linux/input.h>
#include <linux/gpio.h>
#include <linux/interrupt.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/pm_wakeup.h>
#include <linux/gpio/driver.h>

#define HALL_GPIO_FALLBACK	992
#define HALL_TLMM_PIN		80
#define HALL_KEY_HIGH		253
#define HALL_KEY_LOW		252
#define HALL_PROC_NAME		"xtchall"

struct hall_data {
	struct input_dev *input;
	int gpio;
	int irq;
	int key;
	int status;
	struct delayed_work dwork;
};

static struct hall_data *hall;

static int hall_gpio_match(struct gpio_chip *chip, void *data)
{
	if (!chip->parent || !chip->parent->of_node)
		return 0;
	return of_device_is_compatible(chip->parent->of_node,
				       "qcom,monaco-pinctrl");
}

static int hall_resolve_gpio(void)
{
	struct gpio_chip *chip;

	chip = gpiochip_find(NULL, hall_gpio_match);
	if (chip)
		return chip->base + HALL_TLMM_PIN;
	return HALL_GPIO_FALLBACK;
}

static void hall_delay_work(struct work_struct *work)
{
	struct hall_data *h = container_of(to_delayed_work(work),
					   struct hall_data, dwork);
	const char *msg;
	char *envp[2];
	unsigned int code;
	int curr;

	pm_wakeup_dev_event(&h->input->dev, 300, 0);

	curr = gpio_get_value(h->gpio);
	pr_info("hall_delay_work curr:%d, last:%d\n", curr, h->status);
	if (curr == h->status) {
		pr_info("hall status is the same,filter\n");
		return;
	}
	h->status = curr;

	if (curr) {
		msg = "HALL_MSG=KEY_HIGH";
		code = HALL_KEY_HIGH;
	} else {
		msg = "HALL_MSG=KEY_LOW";
		code = HALL_KEY_LOW;
	}
	h->key = code;
	envp[0] = (char *)msg;
	envp[1] = NULL;

	input_event(h->input, EV_KEY, code, 1);
	input_event(h->input, EV_SYN, 0, 0);
	input_event(h->input, EV_KEY, code, 0);
	input_event(h->input, EV_SYN, 0, 0);
	kobject_uevent_env(&h->input->dev.kobj, KOBJ_CHANGE, envp);
	pr_info("hall_delay_work already report to framework lwc hall uevent report\n");
}

static irqreturn_t hall_irq_handler(int irq, void *dev_id)
{
	return IRQ_WAKE_THREAD;
}

static irqreturn_t hall_thread_handler(int irq, void *dev_id)
{
	pr_info("hall_threadhandler for debug\n");
	cancel_delayed_work_sync(&hall->dwork);
	queue_delayed_work_on(4, system_wq, &hall->dwork, 4);
	return IRQ_HANDLED;
}

static int hall_proc_show(struct seq_file *m, void *v)
{
	pr_info("hall_proc_show status:%d\n", hall->status);
	seq_printf(m, "%d\n", hall->status);
	return 0;
}

static int hall_open_fs(struct inode *inode, struct file *file)
{
	return single_open(file, hall_proc_show, NULL);
}

static const struct file_operations hall_fops = {
	.owner = THIS_MODULE,
	.open = hall_open_fs,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

static int __init hall_init(void)
{
	int ret;

	hall = kzalloc(sizeof(*hall), GFP_KERNEL);
	if (!hall)
		return -ENOMEM;

	hall->input = input_allocate_device();
	if (!hall->input) {
		ret = -ENOMEM;
		goto err_free;
	}
	hall->input->name = "hall_sensor";
	__set_bit(EV_KEY, hall->input->evbit);
	__set_bit(HALL_KEY_HIGH, hall->input->keybit);
	__set_bit(HALL_KEY_LOW, hall->input->keybit);
	ret = input_register_device(hall->input);
	if (ret) {
		pr_err("register input device hall_dev failed! error code: %d\n",
		       ret);
		goto err_input;
	}

	if (!proc_create(HALL_PROC_NAME, 0444, NULL, &hall_fops)) {
		pr_err("hall proc create failed\n");
		ret = -ENOMEM;
		goto err_unreg;
	}

	hall->gpio = hall_resolve_gpio();
	if (hall->gpio < 0) {
		pr_err("hall can not get gpio\n");
		ret = hall->gpio;
		goto err_proc;
	}

	INIT_DELAYED_WORK(&hall->dwork, hall_delay_work);

	ret = gpio_request(hall->gpio, "hall_sensor");
	if (ret) {
		pr_err("hall irq pin request io failed,ret: %d\n", ret);
		goto err_proc;
	}

	hall->status = gpio_get_value(hall->gpio) ? 1 : 0;
	pr_info("hall_status_init status:%d\n", hall->status);
	gpio_direction_input(hall->gpio);
	hall->irq = gpio_to_irq(hall->gpio);
	ret = request_threaded_irq(hall->irq, hall_irq_handler,
				   hall_thread_handler,
				   IRQF_TRIGGER_RISING |
				   IRQF_TRIGGER_FALLING,
				   "myinterrupt", hall);
	if (ret) {
		pr_err("hall can not get irq,ret: %d\n", ret);
		goto err_gpio;
	}

	device_init_wakeup(&hall->input->dev, true);
	irq_set_irq_wake(hall->irq, 1);
	pr_info("hall_init successful\n");
	return 0;

err_gpio:
	gpio_free(hall->gpio);
err_proc:
	remove_proc_entry(HALL_PROC_NAME, NULL);
err_unreg:
	input_unregister_device(hall->input);
err_input:
	input_free_device(hall->input);
err_free:
	kfree(hall);
	hall = NULL;
	pr_err("hall_init failed\n");
	return ret;
}

static void __exit hall_exit(void)
{
	if (!hall)
		return;
	pr_info("hall sensor exit!\n");
	free_irq(hall->irq, hall);
	gpio_free(hall->gpio);
	cancel_delayed_work_sync(&hall->dwork);
	remove_proc_entry(HALL_PROC_NAME, NULL);
	input_unregister_device(hall->input);
	input_free_device(hall->input);
	kfree(hall);
	hall = NULL;
}

module_init(hall_init);
module_exit(hall_exit);

MODULE_DESCRIPTION("MechanicalHallEffectSwitch driver");
MODULE_LICENSE("GPL v2");
MODULE_AUTHOR("longzhiyong <2459647939@qq.com>");
