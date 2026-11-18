def register_modules(registry):
    registry.register(
        name = "drivers/qsh_bridge/qsh_bridge",
        out = "qsh_bridge.ko",
        config = "CONFIG_QCOM_QSH_BRIDGE",
        srcs = [
            # do not sort
            "drivers/qsh_bridge/qsh_bridge_core.c",
            "drivers/qsh_bridge/qsh_bridge.h",
            "include/uapi/linux/qsh_bridge.h",
        ],
        conditional_srcs = {
            "CONFIG_QCOM_QSH_BRIDGE_REGULATOR": {
                True: [
                    # do not sort
                    "drivers/qsh_bridge/qsh_bridge_regulator.c",
                ],
            },
        },
        includes = [
            "include",
        ],
    )
