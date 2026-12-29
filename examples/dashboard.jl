using RocketSim
include(joinpath(@__DIR__, "..", "viz", "dashboard.jl"))
using .RocketSimDashboard
root = normpath(joinpath(@__DIR__, ".."))
motor = load_eng(joinpath(root, "data", "motors", "EXEMPLO_FICTICIO.eng"))
config = load_vertical_config(joinpath(root, "examples", "rocket.toml"))
result = simulate_vertical(motor, config)
launch_dashboard(result, motor)
