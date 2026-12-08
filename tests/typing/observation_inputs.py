from swarm_net.models import DroneState, Vec3

position = Vec3(0, 0, 0)
scalar = DroneState("sample", position, battery=50.0)
nested_list = DroneState.from_battery_reading("sample", position, [(50.0,)])
nested_tuple = DroneState.from_battery_reading("sample", position, ([50.0],))
assert scalar.charge() == nested_list.charge() == nested_tuple.charge() == 50.0
