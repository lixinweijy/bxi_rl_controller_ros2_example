from bxi_example_py_elf3.framework.mod_api import ModDefinition, ResourceKey
from .policy import OdmPolicy
from .state import OdmState

POLICY = ResourceKey[OdmPolicy]("com.xmz.odm_without_arm/policy")


def create_mod(context):
    context.register_resource(POLICY, lambda asset: OdmPolicy(
        asset.asset("assets/config.json"), asset.asset("assets/withoutArm_kd_xbs_v22.onnx"),
        asset.asset("assets/elf4_xmz.urdf")), policy="on_demand")
    handle = context.resource(POLICY)
    return ModDefinition(state_factories={"walk": lambda state: OdmState(state.name, state.state_id, handle)})
