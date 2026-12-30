module RocketSim

using DifferentialEquations
using TOML

include("motor.jl")
include("vertical.jl")
include("atmosphere.jl")
include("flight3d.jl")
include("card.jl")
include("aero.jl")
include("mission.jl")
include("sites.jl")

export MotorCurve, load_eng, thrust_at, remaining_propellant
export VerticalConfig, load_vertical_config, simulate_vertical, vacuum_rhs!, vacuum_problem, vacuum_solution
export Atmosphere, standard_atmosphere, air_at, parse_openmeteo, fetch_openmeteo, simulate_flight
export LaunchCard, load_card, stability, drag_coefficient_at, flutter_speed, fly_mission, write_telemetry, mission_report
export LaunchSite, LAUNCH_SITES, rank_sites

end # module
