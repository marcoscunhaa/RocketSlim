module RocketSim

using DifferentialEquations
using TOML
using Dates

include("motor.jl")
include("vertical.jl")
include("atmosphere.jl")
include("flight3d.jl")
include("card.jl")
include("aero.jl")
include("mission.jl")
include("sites.jl")
include("orbital.jl")

export MotorCurve, load_eng, thrust_at, remaining_propellant
export VerticalConfig, load_vertical_config, simulate_vertical, vacuum_rhs!, vacuum_problem, vacuum_solution
export Atmosphere, standard_atmosphere, air_at, parse_openmeteo, fetch_openmeteo, simulate_flight
export LaunchCard, load_card, stability, drag_coefficient_at, flutter_speed, fly_mission, write_telemetry, mission_report
export LaunchSite, LAUNCH_SITES, rank_sites
export load_vehicle, fly_orbital, orbital_report, orbit_apsides, ussa
export fetch_weather, extend_standard, orbital_weather

end # module
