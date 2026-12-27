"""Let the diffusion generator of demo 07 run without a GPU.

DiffusionPathGenerator calls .cuda() on the model and on its inputs whatever the
parameter `device` says. With this folder on PYTHONPATH those calls do nothing
in the planner process; every other process is left alone.
"""

import sys

if any("deburring_path_planner" in argument for argument in sys.orig_argv):
    import torch
    from lightning_fabric.utilities.device_dtype_mixin import _DeviceDtypeModuleMixin

    def stay(self, *_, **__):
        return self

    torch.Tensor.cuda = stay
    torch.nn.Module.cuda = stay
    _DeviceDtypeModuleMixin.cuda = stay
