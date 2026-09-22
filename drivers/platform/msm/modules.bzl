load(":drivers/platform/msm/ep_pcie/modules.bzl", register_ep_pcie = "register_modules")
load(":drivers/platform/msm/mhi_dev/modules.bzl", register_mhi_dev = "register_modules")

def register_modules(registry):
    register_ep_pcie(registry)
    register_mhi_dev(registry)
