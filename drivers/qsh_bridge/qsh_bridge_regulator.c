// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <linux/err.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/string.h>

#include "qsh_bridge.h"

#define QSH_BRIDGE_RAIL_MODE_COUNT \
	(QSH_BRIDGE_POWER_RAIL_MODE_RM + 1)

struct qsh_bridge_regulator_mode {
	bool valid;
	bool enable;
	int voltage_uv;
	int load_ua;
};

struct qsh_bridge_regulator_rail {
	char name[QSH_BRIDGE_RAIL_NAME_MAX];
	const char *supply_name;
	struct qsh_bridge_regulator_mode modes[QSH_BRIDGE_RAIL_MODE_COUNT];
};

struct qsh_bridge_regulator_data {
	struct qsh_bridge_regulator_rail rails[QSH_BRIDGE_RAIL_MAX];
	unsigned int rail_count;
};

struct qsh_bridge_regulator_client {
	struct regulator *regulators[QSH_BRIDGE_RAIL_MAX];
	u32 modes[QSH_BRIDGE_RAIL_MAX];
	bool enabled[QSH_BRIDGE_RAIL_MAX];
};

static struct qsh_bridge_regulator_rail *
qsh_bridge_regulator_get(struct qsh_bridge_regulator_data *data, u32 rail_id)
{
	if (rail_id >= data->rail_count)
		return NULL;

	return &data->rails[rail_id];
}

static int qsh_bridge_regulator_validate_supply(struct device *dev,
						const char *supply_name)
{
	struct regulator *regulator;

	regulator = regulator_get_optional(dev, supply_name);
	if (IS_ERR(regulator))
		return PTR_ERR(regulator);

	regulator_put(regulator);
	return 0;
}

static int qsh_bridge_regulator_mode_from_node(struct device_node *mode_np,
					       u32 *mode)
{
	if (of_node_name_eq(mode_np, "generic_off"))
		*mode = QSH_BRIDGE_POWER_RAIL_MODE_OFF;
	else if (of_node_name_eq(mode_np, "generic_standby"))
		*mode = QSH_BRIDGE_POWER_RAIL_MODE_LPM;
	else if (of_node_name_eq(mode_np, "generic_active"))
		*mode = QSH_BRIDGE_POWER_RAIL_MODE_NPM;
	else
		return -EINVAL;

	return 0;
}

static int qsh_bridge_regulator_read_voltage(struct device_node *mode_np)
{
	u32 value;
	int ret;

	if (of_find_property(mode_np, "qcom,voltage-microvolt", NULL)) {
		ret = of_property_read_u32(mode_np, "qcom,voltage-microvolt",
					   &value);
		if (ret)
			return ret;
		return value > INT_MAX ? -ERANGE : value;
	}
	if (of_find_property(mode_np, "voltage-microvolt", NULL)) {
		ret = of_property_read_u32(mode_np, "voltage-microvolt", &value);
		if (ret)
			return ret;
		return value > INT_MAX ? -ERANGE : value;
	}

	/* PAM mode tables express voltage in millivolts. */
	if (!of_find_property(mode_np, "voltage", NULL))
		return 0;
	ret = of_property_read_u32(mode_np, "voltage", &value);
	if (ret)
		return ret;
	if (value > INT_MAX / 1000)
		return -ERANGE;

	return value * 1000;
}

static int
qsh_bridge_regulator_parse_modes(struct device *dev,
				 struct device_node *mode_config_np,
				 struct qsh_bridge_regulator_rail *rail,
				 unsigned int *parsed_modes)
{
	struct device_node *modes_np, *mode_np;
	int parsed = 0;

	*parsed_modes = 0;
	modes_np = of_get_child_by_name(mode_config_np, "pam-modes");
	if (!modes_np)
		modes_np = of_get_child_by_name(mode_config_np, "qcom,modes");
	if (!modes_np)
		return 0;

	for_each_available_child_of_node(modes_np, mode_np) {
		struct qsh_bridge_regulator_mode *config;
		u32 mode;
		u32 enable;
		u32 load_ua;
		const char *enable_prop;
		int ret;

		ret = qsh_bridge_regulator_mode_from_node(mode_np, &mode);
		if (ret) {
			dev_err(dev, "unsupported power-rail mode %pOFn\n", mode_np);
			of_node_put(mode_np);
			of_node_put(modes_np);
			return ret;
		}

		config = &rail->modes[mode];
		if (config->valid) {
			dev_err(dev, "duplicate power-rail mode %pOFn\n", mode_np);
			of_node_put(mode_np);
			of_node_put(modes_np);
			return -EINVAL;
		}

		config->valid = true;
		config->voltage_uv = qsh_bridge_regulator_read_voltage(mode_np);
		if (config->voltage_uv < 0) {
			dev_err(dev, "invalid voltage in %pOFn\n", mode_np);
			of_node_put(mode_np);
			of_node_put(modes_np);
			return config->voltage_uv;
		}

		ret = of_property_read_u32(mode_np, "qcom,load-microamp",
					   &load_ua);
		if (ret || load_ua > INT_MAX) {
			dev_err(dev, "missing or invalid qcom,load-microamp in %pOFn\n",
				mode_np);
			of_node_put(mode_np);
			of_node_put(modes_np);
			return ret ? ret : -ERANGE;
		}
		config->load_ua = load_ua;

		enable_prop = of_find_property(mode_np, "qcom,enable", NULL) ?
			"qcom,enable" : "enable";
		if (of_find_property(mode_np, enable_prop, NULL)) {
			ret = of_property_read_u32(mode_np, enable_prop, &enable);
			if (ret || enable > 1) {
				dev_err(dev, "invalid %s in %pOFn\n", enable_prop,
					mode_np);
				of_node_put(mode_np);
				of_node_put(modes_np);
				return ret ? ret : -EINVAL;
			}
			config->enable = enable != 0;
		} else {
			config->enable = mode != QSH_BRIDGE_POWER_RAIL_MODE_OFF;
		}

		parsed++;
	}

	of_node_put(modes_np);
	if (!parsed)
		return -EINVAL;
	if (!rail->modes[QSH_BRIDGE_POWER_RAIL_MODE_OFF].valid ||
	    !rail->modes[QSH_BRIDGE_POWER_RAIL_MODE_LPM].valid ||
	    !rail->modes[QSH_BRIDGE_POWER_RAIL_MODE_NPM].valid) {
		dev_err(dev, "mode table for rail %s must define off, standby, and active\n",
			rail->name);
		return -EINVAL;
	}

	*parsed_modes = parsed;
	return 0;
}

static bool qsh_bridge_regulator_has_mode_table(struct device_node *node)
{
	struct device_node *modes_np;

	modes_np = of_get_child_by_name(node, "pam-modes");
	if (!modes_np)
		modes_np = of_get_child_by_name(node, "qcom,modes");
	if (!modes_np)
		return false;

	of_node_put(modes_np);
	return true;
}

/* Return a referenced node that owns the mode table, if one is configured. */
static struct device_node *
qsh_bridge_regulator_get_mode_config(struct device *dev,
				     struct device_node *rail_np)
{
	struct device_node *child, *mode_config_np = NULL;

	if (qsh_bridge_regulator_has_mode_table(rail_np))
		mode_config_np = of_node_get(rail_np);

	for_each_available_child_of_node(rail_np, child) {
		if (!qsh_bridge_regulator_has_mode_table(child))
			continue;

		if (mode_config_np) {
			dev_err(dev,
				"multiple mode tables configured under %pOFn\n",
				rail_np);
			of_node_put(child);
			of_node_put(mode_config_np);
			return ERR_PTR(-EINVAL);
		}

		/* Keep a reference after the child iterator advances. */
		mode_config_np = of_node_get(child);
	}

	return mode_config_np;
}

static int qsh_bridge_regulator_apply_mode(struct qsh_bridge_regulator_rail *rail,
					   struct regulator *regulator,
					   u32 mode)
{
	struct qsh_bridge_regulator_mode *config;
	u32 config_mode = mode;
	int ret;

	if (mode > QSH_BRIDGE_POWER_RAIL_MODE_RM)
		return -EINVAL;

	/* RM has no separate PAM table entry; retain its NPM-equivalent policy. */
	if (mode == QSH_BRIDGE_POWER_RAIL_MODE_RM)
		config_mode = QSH_BRIDGE_POWER_RAIL_MODE_NPM;
	config = &rail->modes[config_mode];
	if (!config->valid)
		return -EINVAL;

	/* Submit this open client's profile. The regulator core combines it with
	 * requests made through other regulator consumer handles.
	 */
	if (mode == QSH_BRIDGE_POWER_RAIL_MODE_OFF) {
		/* Drop this consumer's voltage constraint when it releases the rail. */
		ret = regulator_set_voltage(regulator, 0, INT_MAX);
		if (ret)
			return ret;
	} else if (config->voltage_uv > 0) {
		ret = regulator_set_voltage(regulator, config->voltage_uv,
					    config->voltage_uv);
		if (ret)
			return ret;
	}

	ret = regulator_set_load(regulator, config->load_ua);
	return ret;
}

static int
qsh_bridge_regulator_set_client_mode(struct device *dev,
				     struct qsh_bridge_regulator_rail *rail,
				     struct qsh_bridge_regulator_client *client,
				     u32 rail_id, u32 mode)
{
	u32 config_mode = mode;
	u32 old_mode = client->modes[rail_id];
	bool enable, old_enabled = client->enabled[rail_id];
	struct regulator *regulator = client->regulators[rail_id];
	int ret;

	if (mode > QSH_BRIDGE_POWER_RAIL_MODE_RM)
		return -EINVAL;
	if (mode == QSH_BRIDGE_POWER_RAIL_MODE_RM)
		config_mode = QSH_BRIDGE_POWER_RAIL_MODE_NPM;
	if (!rail->modes[config_mode].valid)
		return -EINVAL;

	ret = qsh_bridge_regulator_apply_mode(rail, regulator, mode);
	if (ret)
		goto rollback_profile;

	enable = mode != QSH_BRIDGE_POWER_RAIL_MODE_OFF &&
		rail->modes[config_mode].enable;
	if (enable != old_enabled) {
		ret = enable ? regulator_enable(regulator) :
			regulator_disable(regulator);
		if (ret)
			goto rollback_profile;
	}

	client->enabled[rail_id] = enable;
	client->modes[rail_id] = mode;
	return 0;

rollback_profile:
	if (qsh_bridge_regulator_apply_mode(rail, regulator, old_mode))
		dev_err(dev, "failed to restore client profile for rail %s\n",
			rail->name);
	return ret;
}

static int qsh_bridge_regulator_open_client(struct device *dev,
					    void *private_data,
					    void **client_data)
{
	struct qsh_bridge_regulator_data *data = private_data;
	struct qsh_bridge_regulator_client *client;
	unsigned int i;

	client = kzalloc(sizeof(*client), GFP_KERNEL);
	if (!client)
		return -ENOMEM;

	for (i = 0; i < data->rail_count; i++) {
		client->regulators[i] = regulator_get_optional(dev,
							       data->rails[i].supply_name);
		if (IS_ERR(client->regulators[i])) {
			int ret = PTR_ERR(client->regulators[i]);

			client->regulators[i] = NULL;
			while (i--)
				regulator_put(client->regulators[i]);
			kfree(client);
			return ret;
		}
	}

	*client_data = client;
	return 0;
}

static long
qsh_bridge_regulator_ioctl(struct device *dev, void *private_data,
			   void *client_private,
			   struct qsh_bridge_request *request,
			   bool *copy_back)
{
	struct qsh_bridge_regulator_data *data = private_data;
	struct qsh_bridge_regulator_client *client = client_private;
	struct qsh_bridge_regulator_rail *rail;
	struct qsh_bridge_rail_lookup *lookup = &request->payload.rail_lookup;
	struct qsh_bridge_rail_vote *vote = &request->payload.rail_vote;
	struct qsh_bridge_rail_status *status = &request->payload.rail_status;
	unsigned int i;
	int ret = 0;

	*copy_back = false;
	switch (request->operation) {
	case QSH_BRIDGE_POWER_RAIL_OP_LOOKUP:
		lookup->rail_name[QSH_BRIDGE_RAIL_NAME_MAX - 1] = '\0';
		lookup->rail_id = QSH_BRIDGE_RAIL_MAX;
		for (i = 0; i < data->rail_count; i++) {
			if (!strcmp(lookup->rail_name, data->rails[i].name)) {
				lookup->rail_id = i;
				break;
			}
		}
		if (lookup->rail_id == QSH_BRIDGE_RAIL_MAX) {
			dev_dbg(dev, "rail lookup failed: name=%s\n",
				lookup->rail_name);
			return -ENOENT;
		}
		*copy_back = true;
		dev_dbg(dev, "rail lookup name=%s id=%u\n", lookup->rail_name,
			lookup->rail_id);
		break;

	case QSH_BRIDGE_POWER_RAIL_OP_VOTE:
		rail = qsh_bridge_regulator_get(data, vote->rail_id);
		if (!rail || !client || !client->regulators[vote->rail_id] ||
		    vote->mode > QSH_BRIDGE_POWER_RAIL_MODE_RM) {
			dev_dbg(dev, "invalid power-rail vote: id=%u mode=%u\n",
				vote->rail_id, vote->mode);
			return -EINVAL;
		}
		dev_dbg(dev, "power-rail vote name=%s id=%u mode=%u enabled=%d\n",
			rail->name, vote->rail_id, vote->mode,
			client->enabled[vote->rail_id]);
		ret = qsh_bridge_regulator_set_client_mode(dev, rail, client,
							   vote->rail_id,
							   vote->mode);
		dev_dbg(dev, "power-rail vote result: name=%s requested_mode=%u client_mode=%u enabled=%d ret=%d\n",
			rail->name, vote->mode, client->modes[vote->rail_id],
			client->enabled[vote->rail_id], ret);
		break;

	case QSH_BRIDGE_POWER_RAIL_OP_STATUS:
		rail = qsh_bridge_regulator_get(data, status->rail_id);
		if (!rail || !client || !client->regulators[status->rail_id])
			return -EINVAL;
		status->mode = client->modes[status->rail_id];
		status->enabled =
			regulator_is_enabled(client->regulators[status->rail_id]);
		if (status->enabled < 0)
			status->enabled = client->enabled[status->rail_id];
		*copy_back = true;
		dev_dbg(dev, "power-rail status name=%s id=%u mode=%u enabled=%d\n",
			rail->name, status->rail_id, status->mode, status->enabled);
		break;

	default:
		return -ENOTTY;
	}

	return ret;
}

static void
qsh_bridge_regulator_release_client(struct device *dev, void *private_data,
				    void **client_data)
{
	struct qsh_bridge_regulator_data *data = private_data;
	struct qsh_bridge_regulator_client *client = *client_data;
	unsigned int i;

	if (!client)
		return;

	for (i = 0; i < data->rail_count; i++) {
		struct qsh_bridge_regulator_rail *rail = &data->rails[i];
		struct regulator *regulator = client->regulators[i];
		int ret;

		if (!regulator)
			continue;

		ret = regulator_set_load(regulator, 0);
		if (ret)
			dev_err(dev, "failed to clear client load for rail %s (%d)\n",
				rail->name, ret);

		if (client->enabled[i]) {
			ret = regulator_disable(regulator);
			if (ret)
				dev_err(dev,
					"failed to disable client rail %s on close (%d)\n",
						rail->name, ret);
		}

		ret = regulator_set_voltage(regulator, 0, INT_MAX);
		if (ret)
			dev_err(dev,
				"failed to clear client voltage constraint for rail %s (%d)\n",
				rail->name, ret);

		regulator_put(regulator);
	}

	*client_data = NULL;
	kfree(client);
}

static int
qsh_bridge_regulator_parse_child(struct device *dev,
				 struct device_node *rail_np,
				 struct qsh_bridge_regulator_rail *rail)
{
	struct device_node *mode_config_np, *provider_np;
	const char *name, *supply_name;
	const char *mode_count_prop;
	char supply_prop[64];
	unsigned int parsed_modes;
	u32 mode_count = 0;
	bool mode_count_present;
	int ret;

	if (of_property_read_string(rail_np, "qcom,rail-name", &name) &&
	    of_property_read_string(rail_np, "pam-name", &name))
		name = rail_np->name;
	strscpy(rail->name, name, sizeof(rail->name));

	mode_count_prop = "qcom,pam-mode-count";
	mode_count_present = of_find_property(rail_np, mode_count_prop, NULL);
	if (!mode_count_present) {
		mode_count_prop = "pam-mode-count";
		mode_count_present = of_find_property(rail_np, mode_count_prop,
						      NULL);
	}
	if (mode_count_present) {
		ret = of_property_read_u32(rail_np, mode_count_prop, &mode_count);
		if (ret)
			return ret;
		if (!mode_count || mode_count > QSH_BRIDGE_POWER_RAIL_MODE_NPM + 1) {
			dev_err(dev, "invalid %s %u for rail %s\n", mode_count_prop,
				mode_count, rail->name);
			return -EINVAL;
		}
	}

	ret = of_property_read_string(rail_np, "qcom,supply-name", &supply_name);
	if (ret)
		return ret;

	ret = snprintf(supply_prop, sizeof(supply_prop), "%s-supply", supply_name);
	if (ret < 0 || ret >= (int)sizeof(supply_prop))
		return -EINVAL;

	/* Regulator consumer supplies belong on the bridge device node. */
	provider_np = of_parse_phandle(dev->of_node, supply_prop, 0);
	if (!provider_np) {
		dev_err(dev, "missing %s on bridge node\n", supply_prop);
		return -EINVAL;
	}
	of_node_put(provider_np);

	/* Mode data is separate from the bridge-level regulator phandle. */
	mode_config_np = qsh_bridge_regulator_get_mode_config(dev, rail_np);
	if (IS_ERR(mode_config_np))
		return PTR_ERR(mode_config_np);
	if (!mode_config_np) {
		dev_err(dev, "missing per-mode configuration for rail %s\n",
			rail->name);
		return -EINVAL;
	}

	parsed_modes = 0;
	ret = qsh_bridge_regulator_parse_modes(dev, mode_config_np, rail,
					       &parsed_modes);
	if (!ret && mode_count_present && mode_count != parsed_modes) {
		dev_err(dev,
			"%s mismatch for rail %s: declared %u, parsed %u\n",
			mode_count_prop, rail->name, mode_count, parsed_modes);
		ret = -EINVAL;
	}
	if (ret)
		goto out_put_mode_config;

	ret = qsh_bridge_regulator_validate_supply(dev, supply_name);
	if (ret)
		goto out_put_mode_config;
	rail->supply_name = supply_name;
	ret = 0;

out_put_mode_config:
	if (mode_config_np)
		of_node_put(mode_config_np);
	return ret;
}

static void qsh_bridge_regulator_release(struct qsh_bridge_regulator_data *data)
{
	kfree(data);
}

static int qsh_bridge_regulator_init(struct device *dev, void **private_data)
{
	struct qsh_bridge_regulator_data *data;
	struct device_node *np = dev->of_node;
	struct device_node *feature_np;
	struct device_node *rail_np;
	const char *rail_name;
	const char *supply_name;
	int count, supply_count, i, ret;

	if (!np)
		return -EOPNOTSUPP;
	feature_np = of_get_child_by_name(np, "power-rails");
	if (!feature_np || !of_device_is_available(feature_np)) {
		of_node_put(feature_np);
		return -EOPNOTSUPP;
	}

	data = kzalloc(sizeof(*data), GFP_KERNEL);
	if (!data) {
		of_node_put(feature_np);
		return -ENOMEM;
	}

	count = of_get_available_child_count(feature_np);
	if (count > 0) {
		if (count > QSH_BRIDGE_RAIL_MAX) {
			ret = -E2BIG;
			goto err_release;
		}

		for_each_available_child_of_node(feature_np, rail_np) {
			struct qsh_bridge_regulator_rail *rail;

			rail = &data->rails[data->rail_count++];
			ret = qsh_bridge_regulator_parse_child(dev, rail_np, rail);
			if (ret) {
				dev_dbg(dev, "invalid regulator feature data in %pOFn\n",
					rail_np);
				of_node_put(rail_np);
				goto err_release;
			}
		}
	} else {
		u32 mode_loads[QSH_BRIDGE_POWER_RAIL_MODE_NPM + 1];
		int mode_load_count;

		count = of_property_count_strings(feature_np, "qcom,rail-names");
		supply_count = of_property_count_strings(feature_np, "qcom,supply-names");

		if (count <= 0 && supply_count <= 0) {
			ret = -EOPNOTSUPP;
			goto err_release;
		}
		if (count <= 0 || count > QSH_BRIDGE_RAIL_MAX ||
		    count != supply_count) {
			ret = -EINVAL;
			goto err_release;
		}
		data->rail_count = count;
		mode_load_count = of_property_count_u32_elems(feature_np,
							      "qcom,mode-load-microamps");
		if (mode_load_count != ARRAY_SIZE(mode_loads)) {
			ret = mode_load_count < 0 ? mode_load_count : -EINVAL;
			goto err_release;
		}
		ret = of_property_read_u32_array(feature_np,
						 "qcom,mode-load-microamps",
						 mode_loads,
						 ARRAY_SIZE(mode_loads));
		if (ret)
			goto err_release;
		for (i = 0; i < ARRAY_SIZE(mode_loads); i++) {
			if (mode_loads[i] > INT_MAX) {
				ret = -ERANGE;
				goto err_release;
			}
		}

		for (i = 0; i < count; i++) {
			ret = of_property_read_string_index(feature_np, "qcom,rail-names",
							    i, &rail_name);
			if (ret)
				goto err_release;
			ret = of_property_read_string_index(feature_np, "qcom,supply-names",
							    i, &supply_name);
			if (ret)
				goto err_release;
			ret = qsh_bridge_regulator_validate_supply(dev, supply_name);
			if (ret)
				goto err_release;

			strscpy(data->rails[i].name, rail_name,
				sizeof(data->rails[i].name));
			data->rails[i].supply_name = supply_name;
			data->rails[i].modes[QSH_BRIDGE_POWER_RAIL_MODE_OFF] =
				(struct qsh_bridge_regulator_mode) {
					.valid = true,
					.enable = false,
					.load_ua = mode_loads[QSH_BRIDGE_POWER_RAIL_MODE_OFF],
				};
			data->rails[i].modes[QSH_BRIDGE_POWER_RAIL_MODE_LPM] =
				(struct qsh_bridge_regulator_mode) {
					.valid = true,
					.enable = true,
					.load_ua = mode_loads[QSH_BRIDGE_POWER_RAIL_MODE_LPM],
				};
			data->rails[i].modes[QSH_BRIDGE_POWER_RAIL_MODE_NPM] =
				(struct qsh_bridge_regulator_mode) {
					.valid = true,
					.enable = true,
					.load_ua = mode_loads[QSH_BRIDGE_POWER_RAIL_MODE_NPM],
				};
		}
	}

	*private_data = data;
	of_node_put(feature_np);
	return 0;

err_release:
	of_node_put(feature_np);
	qsh_bridge_regulator_release(data);
	return ret;
}

static void qsh_bridge_regulator_exit(struct device *dev, void *private_data)
{
	(void)dev;
	qsh_bridge_regulator_release(private_data);
}

const struct qsh_bridge_feature_ops qsh_bridge_regulator_feature_ops = {
	.feature = QSH_BRIDGE_FEATURE_POWER_RAIL,
	.name = "power-rail",
	.init = qsh_bridge_regulator_init,
	.open_client = qsh_bridge_regulator_open_client,
	.exit = qsh_bridge_regulator_exit,
	.release_client = qsh_bridge_regulator_release_client,
	.ioctl = qsh_bridge_regulator_ioctl,
};
