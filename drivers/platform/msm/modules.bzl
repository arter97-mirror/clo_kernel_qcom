load(":drivers/platform/msm/ep_pcie/modules.bzl", register_ep_pcie = "register_modules")

def register_modules(registry):
    register_ep_pcie(registry)
