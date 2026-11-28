from bxi_example_py_elf3.framework.mod_api import ModDefinition, ResourceKey
from xmz_v6.policy import V6Policy
from xmz_v6.state import V6State

POLICY = ResourceKey[V6Policy]("com.xmz.v6_stance/policy")


def create_mod(context):
    context.register_resource(POLICY, lambda asset: V6Policy(asset.asset("assets/policy.onnx"), "stance"), policy="startup")
    policy = context.resource(POLICY)
    return ModDefinition(state_factories={"stance": lambda state: V6State(state.name, state.state_id, policy)})
