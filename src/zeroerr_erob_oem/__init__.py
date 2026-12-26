"""Newton discovers this package from its installed newton.actuators entry point."""


def register():
    from newton.actuators import ComponentKind, register_actuator_component
    from .servo import ERob110V6

    register_actuator_component("ZeroErrERob110V6API", ERob110V6, ComponentKind.CONTROL, namespace="erob")
    from .six import ERobSixV4

    register_actuator_component("ZeroErrERobSixV4API", ERobSixV4, ComponentKind.CONTROL, namespace="erob")
