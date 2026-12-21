// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goodix Fingerprint Driver (TEE / Trusty platform device) for Unisoc UMS9230 5.15
 * Matches stock X6525 /fingerprint@1 ("goodix,goodix-fp") and gf_fingerprint.default.so ABI:
 *  - Char device: /dev/goodix_fp
 *  - Netlink protocol: NETLINK_TEST (25), reported to HAL via GF_IOC_INIT
 *  - Lazy GPIO/IRQ/regulator acquisition on open() so silead_fp & goodix_fp coexist cleanly
 */

#include <linux/init.h>
#include <linux/module.h>
#include <linux/ioctl.h>
#include <linux/fs.h>
#include <linux/device.h>
#include <linux/input.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/compat.h>
#include <linux/delay.h>
#include <linux/uaccess.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/gpio.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/pm_wakeup.h>
#include <linux/cdev.h>
#include <linux/spinlock.h>
#include <linux/notifier.h>
#include <net/sock.h>
#include <net/netlink.h>
#ifdef CONFIG_PULSECORE
#include <linux/pulsecore.h>
#endif

#define GF_DEV_NAME          "goodix_fp"
#define GF_CLASS_NAME        "goodix_fp"
#define GF_INPUT_NAME        "qwerty"
#define GF_NETLINK_ROUTE     25
#define GF_NL_MAX_MSGSIZE    32

#define GF_NET_EVENT_IRQ        1
#define GF_NET_EVENT_FB_BLACK   2
#define GF_NET_EVENT_FB_UNBLACK 3

#define GF_AVDD_MIN_UV       2800000
#define GF_AVDD_MAX_UV       3300000

enum gf_key_event {
	GF_KEY_NONE = 0,
	GF_KEY_HOME,
	GF_KEY_POWER,
	GF_KEY_MENU,
	GF_KEY_BACK,
	GF_KEY_CAMERA,
};

struct gf_key {
	enum gf_key_event key;
	u32 value;
};

enum gf_nav_event {
	GF_NAV_NONE = 0,
	GF_NAV_FINGER_UP,
	GF_NAV_FINGER_DOWN,
	GF_NAV_UP,
	GF_NAV_DOWN,
	GF_NAV_LEFT,
	GF_NAV_RIGHT,
	GF_NAV_CLICK,
	GF_NAV_HEAVY,
	GF_NAV_LONG_PRESS,
	GF_NAV_DOUBLE_CLICK,
};

struct gf_ioc_chip_info {
	u8 vendor_id;
	u8 mode;
	u8 operation;
	u8 reserved[5];
};

#define GF_IOC_MAGIC            'g'
#define GF_IOC_INIT             _IOR(GF_IOC_MAGIC, 0, u8)
#define GF_IOC_EXIT             _IO(GF_IOC_MAGIC, 1)
#define GF_IOC_RESET            _IO(GF_IOC_MAGIC, 2)
#define GF_IOC_ENABLE_IRQ       _IO(GF_IOC_MAGIC, 3)
#define GF_IOC_DISABLE_IRQ      _IO(GF_IOC_MAGIC, 4)
#define GF_IOC_ENABLE_SPI_CLK   _IOW(GF_IOC_MAGIC, 5, u32)
#define GF_IOC_DISABLE_SPI_CLK  _IO(GF_IOC_MAGIC, 6)
#define GF_IOC_ENABLE_POWER     _IO(GF_IOC_MAGIC, 7)
#define GF_IOC_DISABLE_POWER    _IO(GF_IOC_MAGIC, 8)
#define GF_IOC_INPUT_KEY_EVENT  _IOW(GF_IOC_MAGIC, 9, struct gf_key)
#define GF_IOC_ENTER_SLEEP_MODE _IO(GF_IOC_MAGIC, 10)
#define GF_IOC_GET_FW_INFO      _IOR(GF_IOC_MAGIC, 11, u8)
#define GF_IOC_REMOVE           _IO(GF_IOC_MAGIC, 12)
#define GF_IOC_CHIP_INFO        _IOW(GF_IOC_MAGIC, 13, struct gf_ioc_chip_info)
#define GF_IOC_NAV_EVENT        _IOW(GF_IOC_MAGIC, 14, u32)

struct gf_dev {
	struct platform_device *pdev;
	struct device *dev;
	struct cdev cdev;
	dev_t devt;
	struct class *cls;
	struct input_dev *input;
	struct wakeup_source *ws;
	struct regulator *avdd;
	struct mutex lock;
	spinlock_t irq_lock;
	int irq_gpio;
	int reset_gpio;
	int irq;
	bool hw_acquired;
	bool irq_enabled;
	bool power_enabled;
	unsigned int users;
#ifdef CONFIG_PULSECORE
	struct notifier_block screen_nb;
	bool screen_nb_registered;
#endif
};

static struct sock *gf_nl_sk;
static u32 gf_nl_pid;
static struct gf_dev *g_gf_dev;

static int gf_sendnlmsg(char msg)
{
	struct sk_buff *skb;
	struct nlmsghdr *nlh;
	int len = NLMSG_SPACE(GF_NL_MAX_MSGSIZE);
	int ret;

	if (!gf_nl_sk || !gf_nl_pid)
		return -ENODEV;

	skb = alloc_skb(len, GFP_ATOMIC);
	if (!skb)
		return -ENOMEM;

	nlh = nlmsg_put(skb, 0, 0, 0, GF_NL_MAX_MSGSIZE, 0);
	if (!nlh) {
		kfree_skb(skb);
		return -EMSGSIZE;
	}

	NETLINK_CB(skb).portid = 0;
	NETLINK_CB(skb).dst_group = 0;
	*(char *)NLMSG_DATA(nlh) = msg;

	ret = netlink_unicast(gf_nl_sk, skb, gf_nl_pid, MSG_DONTWAIT);
	return ret > 0 ? 0 : ret;
}

static void gf_nl_data_ready(struct sk_buff *__skb)
{
	struct sk_buff *skb;
	struct nlmsghdr *nlh;

	skb = skb_get(__skb);
	if (skb && skb->len >= NLMSG_SPACE(0)) {
		nlh = nlmsg_hdr(skb);
		gf_nl_pid = nlh->nlmsg_pid;
	}
	if (skb)
		kfree_skb(skb);
}

static int gf_netlink_init(void)
{
	struct netlink_kernel_cfg cfg = {
		.input = gf_nl_data_ready,
	};

	gf_nl_sk = netlink_kernel_create(&init_net, GF_NETLINK_ROUTE, &cfg);
	if (!gf_nl_sk) {
		pr_err("goodix_fp: failed to create netlink socket %d\n", GF_NETLINK_ROUTE);
		return -ENOMEM;
	}
	return 0;
}

static void gf_netlink_exit(void)
{
	if (gf_nl_sk) {
		netlink_kernel_release(gf_nl_sk);
		gf_nl_sk = NULL;
	}
	gf_nl_pid = 0;
}

#ifdef CONFIG_PULSECORE
static int gf_screen_notifier_cb(struct notifier_block *nb,
				 unsigned long action, void *data)
{
	if (action)
		gf_sendnlmsg(GF_NET_EVENT_FB_UNBLACK);
	else
		gf_sendnlmsg(GF_NET_EVENT_FB_BLACK);
	return NOTIFY_OK;
}
#endif

static void gf_enable_irq(struct gf_dev *gf)
{
	unsigned long flags;

	if (gf->irq <= 0)
		return;
	spin_lock_irqsave(&gf->irq_lock, flags);
	if (!gf->irq_enabled) {
		enable_irq(gf->irq);
		gf->irq_enabled = true;
	}
	spin_unlock_irqrestore(&gf->irq_lock, flags);
}

static void gf_disable_irq(struct gf_dev *gf)
{
	unsigned long flags;

	if (gf->irq <= 0)
		return;
	spin_lock_irqsave(&gf->irq_lock, flags);
	if (gf->irq_enabled) {
		disable_irq_nosync(gf->irq);
		gf->irq_enabled = false;
	}
	spin_unlock_irqrestore(&gf->irq_lock, flags);
}

static irqreturn_t gf_irq_handler(int irq, void *handle)
{
	struct gf_dev *gf = handle;

	if (gf->ws)
		__pm_wakeup_event(gf->ws, 1000);
	gf_sendnlmsg(GF_NET_EVENT_IRQ);
	return IRQ_HANDLED;
}

static int gf_power_on(struct gf_dev *gf)
{
	int rc;

	if (!gf->avdd || gf->power_enabled)
		return 0;

	rc = regulator_set_voltage(gf->avdd, GF_AVDD_MIN_UV, GF_AVDD_MAX_UV);
	if (rc)
		dev_warn(gf->dev, "avdd set_voltage failed: %d\n", rc);

	rc = regulator_enable(gf->avdd);
	if (rc) {
		dev_err(gf->dev, "avdd enable failed: %d\n", rc);
		return rc;
	}
	gf->power_enabled = true;
	msleep(10);
	return 0;
}

static int gf_power_off(struct gf_dev *gf)
{
	int rc;

	if (!gf->avdd || !gf->power_enabled)
		return 0;

	rc = regulator_disable(gf->avdd);
	if (rc)
		dev_err(gf->dev, "avdd disable failed: %d\n", rc);
	gf->power_enabled = false;
	return rc;
}

static void gf_hw_reset(struct gf_dev *gf, unsigned int delay_ms)
{
	if (!gpio_is_valid(gf->reset_gpio))
		return;
	gpio_direction_output(gf->reset_gpio, 0);
	usleep_range(10000, 11000);
	gpio_set_value(gf->reset_gpio, 1);
	if (delay_ms)
		mdelay(delay_ms);
}

static int gf_hw_acquire(struct gf_dev *gf)
{
	struct device_node *np = gf->dev->of_node;
	int rc;

	if (gf->hw_acquired)
		return 0;

	gf->reset_gpio = of_get_named_gpio(np, "fp-gpio-reset", 0);
	if (!gpio_is_valid(gf->reset_gpio)) {
		dev_err(gf->dev, "missing fp-gpio-reset (%d)\n", gf->reset_gpio);
		return -ENODEV;
	}
	gf->irq_gpio = of_get_named_gpio(np, "fp-gpio-irq", 0);
	if (!gpio_is_valid(gf->irq_gpio)) {
		dev_err(gf->dev, "missing fp-gpio-irq (%d)\n", gf->irq_gpio);
		return -ENODEV;
	}

	rc = gpio_request(gf->reset_gpio, "goodix_reset");
	if (rc) {
		dev_err(gf->dev, "gpio_request reset(%d) failed: %d\n", gf->reset_gpio, rc);
		return rc;
	}
	gpio_direction_output(gf->reset_gpio, 1);

	rc = gpio_request(gf->irq_gpio, "goodix_irq");
	if (rc) {
		dev_err(gf->dev, "gpio_request irq(%d) failed: %d\n", gf->irq_gpio, rc);
		goto err_irq_gpio;
	}
	gpio_direction_input(gf->irq_gpio);

	gf->avdd = regulator_get_optional(gf->dev, "avdd");
	if (IS_ERR(gf->avdd)) {
		dev_info(gf->dev, "optional avdd regulator not found (%ld)\n", PTR_ERR(gf->avdd));
		gf->avdd = NULL;
	}
	gf_power_on(gf);

	gf->irq = gpio_to_irq(gf->irq_gpio);
	if (gf->irq < 0) {
		dev_err(gf->dev, "gpio_to_irq(%d) failed: %d\n", gf->irq_gpio, gf->irq);
		rc = gf->irq;
		goto err_irq;
	}

	gf->irq_enabled = true;
	rc = request_threaded_irq(gf->irq, NULL, gf_irq_handler,
				  IRQF_TRIGGER_RISING | IRQF_ONESHOT,
				  "fp-gpio-irq", gf);
	if (rc) {
		dev_err(gf->dev, "request_threaded_irq(%d) failed: %d\n", gf->irq, rc);
		gf->irq = -1;
		gf->irq_enabled = false;
		goto err_irq;
	}
	gf_disable_irq(gf);
	enable_irq_wake(gf->irq);

	gf->hw_acquired = true;
	dev_info(gf->dev, "acquired rst=%d irq_gpio=%d irq=%d avdd=%s\n",
		 gf->reset_gpio, gf->irq_gpio, gf->irq, gf->avdd ? "yes" : "none");
	return 0;

err_irq:
	gf_power_off(gf);
	if (gf->avdd) {
		regulator_put(gf->avdd);
		gf->avdd = NULL;
	}
	gpio_free(gf->irq_gpio);
err_irq_gpio:
	gpio_free(gf->reset_gpio);
	gf->reset_gpio = -1;
	gf->irq_gpio = -1;
	return rc;
}

static void gf_hw_release(struct gf_dev *gf)
{
	if (!gf->hw_acquired)
		return;

	if (gf->irq > 0) {
		disable_irq_wake(gf->irq);
		gf_disable_irq(gf);
		free_irq(gf->irq, gf);
		gf->irq = -1;
	}
	gf_power_off(gf);
	if (gf->avdd) {
		regulator_put(gf->avdd);
		gf->avdd = NULL;
	}
	if (gpio_is_valid(gf->irq_gpio)) {
		gpio_free(gf->irq_gpio);
		gf->irq_gpio = -1;
	}
	if (gpio_is_valid(gf->reset_gpio)) {
		gpio_free(gf->reset_gpio);
		gf->reset_gpio = -1;
	}
	gf->hw_acquired = false;
}

static void gf_report_key(struct gf_dev *gf, unsigned int code, u32 val)
{
	if (!gf->input || !code)
		return;
	input_report_key(gf->input, code, val ? 1 : 0);
	input_sync(gf->input);
}

static long gf_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct gf_dev *gf = filp->private_data;
	u8 netlink_route = GF_NETLINK_ROUTE;
	u8 fw_info = 0;
	struct gf_key k;
	u32 nav = 0;
	unsigned int keycode = 0;
	int retval = 0;

	if (!gf)
		return -ENODEV;
	if (_IOC_TYPE(cmd) != GF_IOC_MAGIC)
		return -ENOTTY;

	switch (cmd) {
	case GF_IOC_INIT:
		if (copy_to_user((void __user *)arg, &netlink_route, sizeof(u8)))
			retval = -EFAULT;
		break;
	case GF_IOC_EXIT:
		break;
	case GF_IOC_RESET:
		gf_hw_reset(gf, 3);
		break;
	case GF_IOC_ENABLE_IRQ:
		gf_enable_irq(gf);
		break;
	case GF_IOC_DISABLE_IRQ:
		gf_disable_irq(gf);
		break;
	case GF_IOC_ENABLE_SPI_CLK:
	case GF_IOC_DISABLE_SPI_CLK:
	case GF_IOC_ENTER_SLEEP_MODE:
	case GF_IOC_CHIP_INFO:
		break;
	case GF_IOC_ENABLE_POWER:
		retval = gf_power_on(gf);
		break;
	case GF_IOC_DISABLE_POWER:
		retval = gf_power_off(gf);
		break;
	case GF_IOC_GET_FW_INFO:
		if (copy_to_user((void __user *)arg, &fw_info, sizeof(u8)))
			retval = -EFAULT;
		break;
	case GF_IOC_REMOVE:
		mutex_lock(&gf->lock);
		gf_hw_release(gf);
		mutex_unlock(&gf->lock);
		break;
	case GF_IOC_INPUT_KEY_EVENT:
		if (copy_from_user(&k, (void __user *)arg, sizeof(k))) {
			retval = -EFAULT;
			break;
		}
		switch (k.key) {
		case GF_KEY_HOME:   keycode = KEY_HOME; break;
		case GF_KEY_POWER:  keycode = KEY_POWER; break;
		case GF_KEY_MENU:   keycode = KEY_MENU; break;
		case GF_KEY_BACK:   keycode = KEY_BACK; break;
		case GF_KEY_CAMERA: keycode = KEY_CAMERA; break;
		default: break;
		}
		gf_report_key(gf, keycode, k.value);
		break;
	case GF_IOC_NAV_EVENT:
		if (copy_from_user(&nav, (void __user *)arg, sizeof(nav))) {
			retval = -EFAULT;
			break;
		}
		switch (nav) {
		case GF_NAV_UP:           keycode = KEY_UP; break;
		case GF_NAV_DOWN:         keycode = KEY_DOWN; break;
		case GF_NAV_LEFT:         keycode = KEY_LEFT; break;
		case GF_NAV_RIGHT:        keycode = KEY_RIGHT; break;
		case GF_NAV_CLICK:        keycode = KEY_VOLUMEDOWN; break;
		case GF_NAV_DOUBLE_CLICK: keycode = KEY_VOLUMEUP; break;
		case GF_NAV_LONG_PRESS:   keycode = KEY_SEARCH; break;
		case GF_NAV_HEAVY:        keycode = KEY_CHAT; break;
		default: break;
		}
		if (keycode) {
			gf_report_key(gf, keycode, 1);
			gf_report_key(gf, keycode, 0);
		}
		break;
	default:
		dev_dbg(gf->dev, "unhandled ioctl nr=%u cmd=0x%x\n", _IOC_NR(cmd), cmd);
		break;
	}

	return retval;
}

#ifdef CONFIG_COMPAT
static long gf_compat_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	return gf_ioctl(filp, cmd, (unsigned long)compat_ptr(arg));
}
#endif

static int gf_open(struct inode *inode, struct file *filp)
{
	struct gf_dev *gf = g_gf_dev;
	int rc = 0;

	if (!gf)
		return -ENODEV;

	mutex_lock(&gf->lock);
	if (gf->users == 0) {
		rc = gf_hw_acquire(gf);
		if (rc) {
			mutex_unlock(&gf->lock);
			return rc;
		}
	}
	gf->users++;
	filp->private_data = gf;
	nonseekable_open(inode, filp);
	mutex_unlock(&gf->lock);
	return 0;
}

static int gf_release(struct inode *inode, struct file *filp)
{
	struct gf_dev *gf = filp->private_data;

	if (!gf)
		return 0;

	mutex_lock(&gf->lock);
	if (gf->users > 0)
		gf->users--;
	if (gf->users == 0)
		gf_hw_release(gf);
	filp->private_data = NULL;
	mutex_unlock(&gf->lock);
	return 0;
}

static const struct file_operations gf_fops = {
	.owner          = THIS_MODULE,
	.unlocked_ioctl = gf_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl   = gf_compat_ioctl,
#endif
	.open           = gf_open,
	.release        = gf_release,
};

static char *gf_devnode(const struct device *dev, umode_t *mode)
{
	if (mode)
		*mode = 0666;
	return kasprintf(GFP_KERNEL, "%s", GF_DEV_NAME);
}

static int gf_probe(struct platform_device *pdev)
{
	struct gf_dev *gf;
	struct device *cdev_node;
	int rc;

	gf = devm_kzalloc(&pdev->dev, sizeof(*gf), GFP_KERNEL);
	if (!gf)
		return -ENOMEM;

	gf->pdev = pdev;
	gf->dev = &pdev->dev;
	gf->irq_gpio = -1;
	gf->reset_gpio = -1;
	gf->irq = -1;
	mutex_init(&gf->lock);
	spin_lock_init(&gf->irq_lock);
	platform_set_drvdata(pdev, gf);

	gf->input = devm_input_allocate_device(&pdev->dev);
	if (gf->input) {
		gf->input->name = GF_INPUT_NAME;
		input_set_capability(gf->input, EV_KEY, KEY_HOME);
		input_set_capability(gf->input, EV_KEY, KEY_POWER);
		input_set_capability(gf->input, EV_KEY, KEY_MENU);
		input_set_capability(gf->input, EV_KEY, KEY_BACK);
		input_set_capability(gf->input, EV_KEY, KEY_CAMERA);
		input_set_capability(gf->input, EV_KEY, KEY_UP);
		input_set_capability(gf->input, EV_KEY, KEY_DOWN);
		input_set_capability(gf->input, EV_KEY, KEY_LEFT);
		input_set_capability(gf->input, EV_KEY, KEY_RIGHT);
		input_set_capability(gf->input, EV_KEY, KEY_VOLUMEDOWN);
		input_set_capability(gf->input, EV_KEY, KEY_VOLUMEUP);
		input_set_capability(gf->input, EV_KEY, KEY_SEARCH);
		input_set_capability(gf->input, EV_KEY, KEY_CHAT);
		rc = input_register_device(gf->input);
		if (rc) {
			dev_warn(&pdev->dev, "input_register_device failed: %d\n", rc);
			gf->input = NULL;
		}
	}

	gf->ws = wakeup_source_register(&pdev->dev, "goodix_fp_ws");

	rc = alloc_chrdev_region(&gf->devt, 0, 1, GF_DEV_NAME);
	if (rc) {
		dev_err(&pdev->dev, "alloc_chrdev_region failed: %d\n", rc);
		goto err_ws;
	}

	cdev_init(&gf->cdev, &gf_fops);
	gf->cdev.owner = THIS_MODULE;
	rc = cdev_add(&gf->cdev, gf->devt, 1);
	if (rc) {
		dev_err(&pdev->dev, "cdev_add failed: %d\n", rc);
		goto err_chrdev;
	}

	gf->cls = class_create(GF_CLASS_NAME);
	if (IS_ERR(gf->cls)) {
		rc = PTR_ERR(gf->cls);
		goto err_cdev;
	}
	gf->cls->devnode = gf_devnode;

	cdev_node = device_create(gf->cls, &pdev->dev, gf->devt, gf, GF_DEV_NAME);
	if (IS_ERR(cdev_node)) {
		rc = PTR_ERR(cdev_node);
		goto err_class;
	}

	rc = gf_netlink_init();
	if (rc)
		goto err_dev;

	g_gf_dev = gf;
#ifdef CONFIG_PULSECORE
	gf->screen_nb.notifier_call = gf_screen_notifier_cb;
	if (!pulsecore_register_screen_notifier(&gf->screen_nb))
		gf->screen_nb_registered = true;
	else
		dev_warn(&pdev->dev, "goodix_fp: failed to register screen notifier\n");
#endif
	dev_info(&pdev->dev, "goodix_fp probed (/dev/%s, netlink=%d)\n",
		 GF_DEV_NAME, GF_NETLINK_ROUTE);
	return 0;

err_dev:
	device_destroy(gf->cls, gf->devt);
err_class:
	class_destroy(gf->cls);
err_cdev:
	cdev_del(&gf->cdev);
err_chrdev:
	unregister_chrdev_region(gf->devt, 1);
err_ws:
	if (gf->ws)
		wakeup_source_unregister(gf->ws);
	return rc;
}

static void gf_remove(struct platform_device *pdev)
{
	struct gf_dev *gf = platform_get_drvdata(pdev);

	if (!gf)
		return;
#ifdef CONFIG_PULSECORE
	if (gf->screen_nb_registered) {
		pulsecore_unregister_screen_notifier(&gf->screen_nb);
		gf->screen_nb_registered = false;
	}
#endif
	g_gf_dev = NULL;
	gf_netlink_exit();
	mutex_lock(&gf->lock);
	gf_hw_release(gf);
	mutex_unlock(&gf->lock);
	device_destroy(gf->cls, gf->devt);
	class_destroy(gf->cls);
	cdev_del(&gf->cdev);
	unregister_chrdev_region(gf->devt, 1);
	if (gf->ws)
		wakeup_source_unregister(gf->ws);
}

static const struct of_device_id gf_of_match[] = {
	{ .compatible = "goodix,goodix-fp" },
	{ }
};
MODULE_DEVICE_TABLE(of, gf_of_match);

static struct platform_driver gf_driver = {
	.driver = {
		.name = GF_DEV_NAME,
		.of_match_table = gf_of_match,
	},
	.probe  = gf_probe,
	.remove = gf_remove,
};

module_platform_driver(gf_driver);

MODULE_AUTHOR("X6525 5.15 Port");
MODULE_DESCRIPTION("Goodix Fingerprint Platform Driver for Unisoc UMS9230 5.15");
MODULE_LICENSE("GPL");
