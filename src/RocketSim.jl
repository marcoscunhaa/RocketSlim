module RocketSim

using DifferentialEquations
using TOML

include("motor.jl")
include("vertical.jl")

export MotorCurve, load_eng, thrust_at, remaining_propellant
export VerticalConfig, load_vertical_config, simulate_vertical, vacuum_rhs!, vacuum_problem, vacuum_solution

end # module
