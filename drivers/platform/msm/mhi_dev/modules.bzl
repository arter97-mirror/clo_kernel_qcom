def register_modules(registry):
    registry.register(
        name = "drivers/platform/msm/mhi_dev/mhi_dev_drv",
        out = "mhi_dev_drv.ko",
        config = "CONFIG_MSM_MHI_DEV",
        srcs = [
            # do not sort
            "drivers/platform/msm/mhi_dev/mhi_mmio.c",
            "drivers/platform/msm/mhi_dev/mhi.c",
            "drivers/platform/msm/mhi_dev/mhi_ring.c",
            "drivers/platform/msm/mhi_dev/mhi_sm.c",
            "drivers/platform/msm/mhi_dev/mhi_uci.c",
        ],
        hdrs = [
            "drivers/platform/msm/mhi_dev/mhi.h",
            "drivers/platform/msm/mhi_dev/mhi_hwio.h",
            "drivers/platform/msm/mhi_dev/mhi_sm.h",
        ],
        deps = [
            "drivers/platform/msm/ep_pcie/ep_pcie_drv",
            "kernel/trace/qcom_ipc_logging",
        ],
    )
    registry.register(
        name = "drivers/platform/msm/mhi_dev/mhi_dev_net",
        out = "mhi_dev_net.ko",
        config = "CONFIG_MSM_MHI_NET_DEV",
        srcs = [
            "drivers/platform/msm/mhi_dev/mhi_dev_net.c",
        ],
        deps = [
            "drivers/platform/msm/mhi_dev/mhi_dev_drv",
        ],
    )
