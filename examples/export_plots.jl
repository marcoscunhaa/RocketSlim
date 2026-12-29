using RocketSim
include(joinpath(@__DIR__, "..", "viz", "plots.jl"))
using .RocketSimPlots
root = normpath(joinpath(@__DIR__, ".."))
motor = load_eng(joinpath(root, "data", "motors", "EXEMPLO_FICTICIO.eng"))
config = load_vertical_config(joinpath(root, "examples", "rocket.toml"))
result = simulate_vertical(motor, config)
paths = save_stage1_plots(result, motor; output_dir=joinpath(root, "results", "plots"))
println("Gráficos gerados:")
foreach(println, paths)
