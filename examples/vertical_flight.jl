using RocketSim

root = normpath(joinpath(@__DIR__, ".."))
motor = load_eng(joinpath(root, "data", "motors", "EXEMPLO_FICTICIO.eng"))
# Os valores abaixo são ilustrativos/fictícios e não representam um foguete real.
config = load_vertical_config(joinpath(root, "examples", "rocket.toml"))

result = simulate_vertical(motor, config)

println("RocketSim — voo vertical (exemplo fictício)")
println("Tempo de queima: $(round(result.burn_time_s, digits=3)) s")
println("Massa inicial: $(round(result.initial_mass_kg, digits=4)) kg")
println("Massa no burnout: $(round(result.burnout_mass_kg, digits=4)) kg")
println("Apogeu: $(round(result.apogee_altitude_m, digits=2)) m")
println("Tempo até apogeu: $(round(result.apogee_time_s, digits=3)) s")
