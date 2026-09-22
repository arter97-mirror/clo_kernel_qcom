def register_modules(registry):
    registry.register(
        name = "drivers/platform/msm/ep_pcie/ep_pcie_drv",
        out = "ep_pcie_drv.ko",
        config = "CONFIG_EP_PCIE",
        srcs = [
            # do not sort
            "drivers/platform/msm/ep_pcie/ep_pcie.c",
            "drivers/platform/msm/ep_pcie/ep_pcie_core.c",
            "drivers/platform/msm/ep_pcie/ep_pcie_phy.c",
            "drivers/platform/msm/ep_pcie/ep_pcie_dbg.c",
        ],
        hdrs = [
            "drivers/platform/msm/ep_pcie/ep_pcie_com.h",
            "drivers/platform/msm/ep_pcie/ep_pcie_phy.h",
            "include/linux/msm_ep_pcie.h",
        ],
        deps = [
            "drivers/clk/qcom/clk-qcom",
            "kernel/trace/qcom_ipc_logging",
        ],
    )
