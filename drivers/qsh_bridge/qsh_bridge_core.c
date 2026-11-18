// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <linux/cdev.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/kref.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include "qsh_bridge.h"

struct qsh_bridge_feature {
	const struct qsh_bridge_feature_ops *ops;
	void *data;
	bool available;
};

struct qsh_bridge_device {
	struct device *dev;
	struct kref refcount;
	struct mutex lock; /* Serializes ioctls and device removal. */
	struct list_head clients;
	struct cdev cdev;
	struct device char_dev;
	dev_t devt;
	struct qsh_bridge_feature *features;
	unsigned int feature_count;
	bool dead;
};

static struct class *qsh_bridge_class;

static void qsh_bridge_device_release(struct kref *ref)
{
	struct qsh_bridge_device *qsh =
		container_of(ref, struct qsh_bridge_device, refcount);

	kfree(qsh);
}

static void qsh_bridge_char_device_release(struct device *dev)
{
	struct qsh_bridge_device *qsh =
		container_of(dev, struct qsh_bridge_device, char_dev);

	kref_put(&qsh->refcount, qsh_bridge_device_release);
}

static const struct qsh_bridge_feature_ops * const qsh_bridge_feature_registry[] = {
#ifdef CONFIG_QCOM_QSH_BRIDGE_REGULATOR
	&qsh_bridge_regulator_feature_ops,
#endif
	NULL,
};

static struct qsh_bridge_feature *
qsh_bridge_find_feature(struct qsh_bridge_device *qsh, u32 feature_id)
{
	unsigned int i;

	for (i = 0; i < qsh->feature_count; i++) {
		if (qsh->features[i].ops->feature == feature_id)
			return &qsh->features[i];
	}

	return NULL;
}

static void qsh_bridge_exit_features(struct qsh_bridge_device *qsh)
{
	unsigned int i = qsh->feature_count;

	while (i--) {
		struct qsh_bridge_feature *feature = &qsh->features[i];

			if (feature->available && feature->ops->exit)
				feature->ops->exit(qsh->dev, feature->data);
			feature->available = false;
		}
}

/* Caller must hold qsh->lock. */
static void qsh_bridge_release_client_features(struct qsh_bridge_device *qsh,
						       struct qsh_bridge_file *client)
{
	unsigned int i = qsh->feature_count;

	while (i--) {
		struct qsh_bridge_feature *feature = &qsh->features[i];

		if (feature->available && feature->ops->open_client &&
		    feature->ops->release_client)
			feature->ops->release_client(qsh->dev, feature->data,
						    &client->feature_data[i]);
	}
}

static void qsh_bridge_shutdown(struct qsh_bridge_device *qsh)
{
	struct qsh_bridge_file *client, *tmp;

	mutex_lock(&qsh->lock);
	qsh->dead = true;
	list_for_each_entry_safe(client, tmp, &qsh->clients, node) {
		qsh_bridge_release_client_features(qsh, client);
		list_del_init(&client->node);
	}
	qsh_bridge_exit_features(qsh);
	qsh->features = NULL;
	qsh->feature_count = 0;
	mutex_unlock(&qsh->lock);
}

static int qsh_bridge_init_features(struct qsh_bridge_device *qsh)
{
	unsigned int count = 0, i;

	while (qsh_bridge_feature_registry[count])
		count++;
	if (!count)
		return 0;

	qsh->features = devm_kcalloc(qsh->dev, count,
				     sizeof(*qsh->features), GFP_KERNEL);
	if (!qsh->features)
		return -ENOMEM;
	qsh->feature_count = count;

	for (i = 0; i < count; i++) {
		struct qsh_bridge_feature *feature = &qsh->features[i];
		int ret;

		feature->ops = qsh_bridge_feature_registry[i];
		ret = feature->ops->init(qsh->dev, &feature->data);
		if (ret) {
			feature->data = NULL;
			if (ret == -EPROBE_DEFER) {
				qsh_bridge_exit_features(qsh);
				return ret;
			}
			if (ret == -EOPNOTSUPP || ret == -ENODEV || ret == -ENOENT)
				dev_dbg(qsh->dev, "%s feature not configured\n",
					feature->ops->name);
			else
				dev_warn(qsh->dev, "%s feature unavailable (%d)\n",
					 feature->ops->name, ret);
			continue;
		}
		feature->available = true;
		dev_dbg(qsh->dev, "%s feature enabled\n", feature->ops->name);
	}
	return 0;
}

static long qsh_bridge_ioctl(struct file *file, unsigned int cmd,
			     unsigned long arg)
{
	struct qsh_bridge_file *client = file->private_data;
	struct qsh_bridge_device *qsh = client->qsh;
	struct qsh_bridge_feature *feature;
	struct qsh_bridge_request request;
	bool copy_back = false;
	long ret;

	if (cmd != QSH_BRIDGE_IOC_REQUEST)
		return -ENOTTY;
	if (copy_from_user(&request, (void __user *)arg, sizeof(request)))
		return -EFAULT;

	mutex_lock(&qsh->lock);
	if (qsh->dead) {
		ret = -ENODEV;
		goto unlock;
	}

	feature = qsh_bridge_find_feature(qsh, request.feature);
	if (!feature || !feature->available || !feature->ops->ioctl) {
		ret = -EOPNOTSUPP;
		goto unlock;
	}

	dev_dbg(qsh->dev, "ioctl feature=%u operation=%u\n",
		request.feature, request.operation);
	ret = feature->ops->ioctl(qsh->dev, feature->data,
				  client->feature_data[feature - qsh->features],
				  &request, &copy_back);

unlock:
	mutex_unlock(&qsh->lock);
	if (ret)
		return ret;

	if (copy_back && copy_to_user((void __user *)arg, &request,
				      sizeof(request)))
		return -EFAULT;

	return 0;
}

static int qsh_bridge_open(struct inode *inode, struct file *file)
{
	struct qsh_bridge_device *qsh =
		container_of(inode->i_cdev, struct qsh_bridge_device, cdev);
	struct qsh_bridge_file *client;
	unsigned int i;
	int ret;

	client = kzalloc(sizeof(*client), GFP_KERNEL);
	if (!client)
		return -ENOMEM;
	client->qsh = qsh;

	mutex_lock(&qsh->lock);
	if (qsh->dead) {
		mutex_unlock(&qsh->lock);
		kfree(client);
		return -ENODEV;
	}
	kref_get(&qsh->refcount);
	if (qsh->feature_count) {
		client->feature_data = kcalloc(qsh->feature_count,
					       sizeof(*client->feature_data),
					       GFP_KERNEL);
		if (!client->feature_data) {
			ret = -ENOMEM;
			goto err_open_client;
		}
	}

	for (i = 0; i < qsh->feature_count; i++) {
		struct qsh_bridge_feature *feature = &qsh->features[i];

		if (!feature->available || !feature->ops->open_client)
			continue;

		ret = feature->ops->open_client(qsh->dev, feature->data,
						&client->feature_data[i]);
		if (ret)
			goto err_open_features;
	}

	list_add_tail(&client->node, &qsh->clients);
	mutex_unlock(&qsh->lock);

	file->private_data = client;
	return 0;

err_open_features:
	while (i--) {
		struct qsh_bridge_feature *feature = &qsh->features[i];

		if (feature->available && feature->ops->open_client &&
		    feature->ops->release_client)
			feature->ops->release_client(qsh->dev, feature->data,
						    &client->feature_data[i]);
	}
err_open_client:
	mutex_unlock(&qsh->lock);
	kfree(client->feature_data);
	kref_put(&qsh->refcount, qsh_bridge_device_release);
	kfree(client);
	return ret;
}

static int qsh_bridge_file_release(struct inode *inode, struct file *file)
{
	struct qsh_bridge_file *client = file->private_data;
	struct qsh_bridge_device *qsh = client->qsh;

	mutex_lock(&qsh->lock);
	if (!qsh->dead)
		qsh_bridge_release_client_features(qsh, client);
	if (!list_empty(&client->node))
		list_del_init(&client->node);
	mutex_unlock(&qsh->lock);

	kref_put(&qsh->refcount, qsh_bridge_device_release);
	kfree(client->feature_data);
	kfree(client);
	return 0;
}

static const struct file_operations qsh_bridge_fops = {
	.owner = THIS_MODULE,
	.open = qsh_bridge_open,
	.release = qsh_bridge_file_release,
	.unlocked_ioctl = qsh_bridge_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = qsh_bridge_ioctl,
#endif
};

static int qsh_bridge_probe(struct platform_device *pdev)
{
	struct qsh_bridge_device *qsh;
	unsigned int i, enabled = 0;
	int ret;

	qsh = kzalloc(sizeof(*qsh), GFP_KERNEL);
	if (!qsh)
		return -ENOMEM;

	kref_init(&qsh->refcount);
	qsh->dev = &pdev->dev;
	mutex_init(&qsh->lock);
	INIT_LIST_HEAD(&qsh->clients);
	ret = qsh_bridge_init_features(qsh);
	if (ret) {
		kref_put(&qsh->refcount, qsh_bridge_device_release);
		return dev_err_probe(&pdev->dev, ret,
				     "sensor hub bridge dependency not ready\n");
	}

	ret = alloc_chrdev_region(&qsh->devt, 0, 1, QSH_BRIDGE_DEVICE_NAME);
	if (ret)
		goto err_features;

	device_initialize(&qsh->char_dev);
	qsh->char_dev.class = qsh_bridge_class;
	qsh->char_dev.parent = &pdev->dev;
	qsh->char_dev.devt = qsh->devt;
	qsh->char_dev.release = qsh_bridge_char_device_release;
	kref_get(&qsh->refcount);
	ret = dev_set_name(&qsh->char_dev, "%s", QSH_BRIDGE_DEVICE_NAME);
	if (ret)
		goto err_put_char_device;

	cdev_init(&qsh->cdev, &qsh_bridge_fops);
	qsh->cdev.owner = THIS_MODULE;
	ret = cdev_device_add(&qsh->cdev, &qsh->char_dev);
	if (ret) {
		qsh_bridge_shutdown(qsh);
		goto err_put_char_device;
	}

	platform_set_drvdata(pdev, qsh);

	for (i = 0; i < qsh->feature_count; i++)
		enabled += qsh->features[i].available;
	dev_dbg(&pdev->dev, "registered sensor hub bridge with %u/%u features\n",
		enabled, qsh->feature_count);
	return 0;

err_put_char_device:
	put_device(&qsh->char_dev);
	unregister_chrdev_region(qsh->devt, 1);
err_features:
	qsh_bridge_exit_features(qsh);
	kref_put(&qsh->refcount, qsh_bridge_device_release);
	return dev_err_probe(&pdev->dev, ret,
			     "failed to register sensor hub bridge\n");
}

static void qsh_bridge_remove(struct platform_device *pdev)
{
	struct qsh_bridge_device *qsh = platform_get_drvdata(pdev);

	cdev_device_del(&qsh->cdev, &qsh->char_dev);
	qsh_bridge_shutdown(qsh);
	unregister_chrdev_region(qsh->devt, 1);
	put_device(&qsh->char_dev);
	kref_put(&qsh->refcount, qsh_bridge_device_release);
}

static const struct of_device_id qsh_bridge_of_match[] = {
	{ .compatible = "qcom,qsh-bridge" },
	{ }
};
MODULE_DEVICE_TABLE(of, qsh_bridge_of_match);

static struct platform_driver qsh_bridge_driver = {
	.probe = qsh_bridge_probe,
	.remove_new = qsh_bridge_remove,
	.driver = {
		.name = "qcom-qsh-bridge",
		.of_match_table = qsh_bridge_of_match,
	},
};

static int __init qsh_bridge_module_init(void)
{
	int ret;

	qsh_bridge_class = class_create(QSH_BRIDGE_DEVICE_NAME);
	if (IS_ERR(qsh_bridge_class))
		return PTR_ERR(qsh_bridge_class);

	ret = platform_driver_register(&qsh_bridge_driver);
	if (ret) {
		class_destroy(qsh_bridge_class);
		return ret;
	}

	return 0;
}

static void __exit qsh_bridge_module_exit(void)
{
	platform_driver_unregister(&qsh_bridge_driver);
	class_destroy(qsh_bridge_class);
}

module_init(qsh_bridge_module_init);
module_exit(qsh_bridge_module_exit);

MODULE_DESCRIPTION("Qualcomm sensor hub feature bridge");
MODULE_LICENSE("GPL");
