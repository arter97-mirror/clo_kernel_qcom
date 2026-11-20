def register_modules(registry):
    registry.register(
        name = "drivers/input/touchscreen/cap1296",
        out = "cap1296.ko",
        config = "CONFIG_TOUCHSCREEN_CAP1296",
        srcs = [
            # do not sort
            "drivers/input/touchscreen/cap1296.c",
            "drivers/input/touchscreen/cap1296.h",
        ],
    )

    registry.register(
        name = "drivers/input/touchscreen/tsc200x-core",
        out = "tsc200x-core.ko",
        config = "CONFIG_TOUCHSCREEN_TSC200X_CORE",
        srcs = [
            # do not sort
            "drivers/input/touchscreen/tsc200x-core.c",
            "drivers/input/touchscreen/tsc200x-core.h",
        ],
    )

    registry.register(
        name = "drivers/input/touchscreen/tsc2004",
        out = "tsc2004.ko",
        config = "CONFIG_TOUCHSCREEN_TSC2004",
        srcs = [
            # do not sort
            "drivers/input/touchscreen/tsc2004.c",
            "drivers/input/touchscreen/tsc200x-core.h",
        ],
        deps = [
            "drivers/input/touchscreen/tsc200x-core",
        ],
    )
