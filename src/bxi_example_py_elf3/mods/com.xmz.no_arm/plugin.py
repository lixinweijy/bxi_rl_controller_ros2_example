from bxi_example_py_elf3.framework.mod_api import ModDefinition, ResourceKey

from .policy import NoArmPolicy
from .state import NoArmState


POLICY = ResourceKey[NoArmPolicy]("com.xmz.no_arm/policy")


def load_policy(context):
    return NoArmPolicy(context.asset("assets/config.json"), context.asset("assets/policy.onnx"),
                       context.asset("assets/arm_cycle.npz"))


def create_mod(context):
    context.register_resource(POLICY, load_policy, policy="on_demand")
    policy = context.resource(POLICY)
    return ModDefinition(state_factories={
        "walk": lambda state: NoArmState(state.name, state.state_id, policy),
    })
