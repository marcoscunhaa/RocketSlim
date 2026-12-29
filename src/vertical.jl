const G0_M_S2 = 9.80665

"""Configuration for a one-dimensional vertical point-mass flight.
`dry_mass_kg` is the complete rocket dry mass EXCLUDING the loaded motor;
`initial_altitude_m` is above the local launch reference level. SI units throughout."""
Base.@kwdef struct VerticalConfig
    dry_mass_kg::Float64
    initial_altitude_m::Float64 = 0.0
    initial_velocity_m_s::Float64 = 0.0
    gravity_m_s2::Float64 = G0_M_S2
    max_time_s::Float64 = 300.0
    relative_tolerance::Float64 = 1e-9
    absolute_tolerance::Float64 = 1e-9
end

"""Load Stage 1 configuration from TOML. All physical values use SI units.
Required key: `dry_mass_kg`; other keys have defaults from `VerticalConfig`."""
function load_vertical_config(path::AbstractString)::VerticalConfig
    d = TOML.parsefile(path)
    haskey(d, "dry_mass_kg") || throw(ArgumentError("TOML precisa definir dry_mass_kg"))
    allowed = Set(("dry_mass_kg", "initial_altitude_m", "initial_velocity_m_s",
                   "gravity_m_s2", "max_time_s", "relative_tolerance", "absolute_tolerance"))
    unknown = setdiff(Set(keys(d)), allowed)
    isempty(unknown) || throw(ArgumentError("Chaves TOML desconhecidas: $(join(sort!(collect(unknown)), ", "))"))
    return VerticalConfig(; (Symbol(k) => Float64(v) for (k, v) in d)...)
end

"""Right-hand side for ideal vertical motion without thrust or drag.
State is `[altitude_m, velocity_m_s]`; derivative is `[m/s, m/s²]`."""
function vacuum_rhs!(du, u, p, t)
    du[1] = u[2]
    du[2] = -p.gravity_m_s2
    return nothing
end

"""Closed-form vacuum trajectory. Inputs: t in s, initial altitude in m,
initial velocity in m/s, gravity in m/s². Returns `(altitude_m, velocity_m_s)`."""
function vacuum_solution(t_s::Real, y0_m::Real, v0_m_s::Real, g_m_s2::Real=G0_M_S2)
    t = Float64(t_s)
    return (Float64(y0_m) + Float64(v0_m_s)*t - 0.5*Float64(g_m_s2)*t^2,
            Float64(v0_m_s) - Float64(g_m_s2)*t)
end

"""First instant at which thrust exceeds weight, or `nothing` if it never does.
Thrust is linear between curve points and mass only decreases, so each segment is
sampled and the first crossing is refined by bisection."""
function liftoff_time(motor::MotorCurve, mass_at, g_m_s2::Float64; samples::Int=100)
    net(t) = thrust_at(motor, t) - mass_at(t) * g_m_s2
    net(0.0) > 0 && return 0.0
    previous = 0.0
    for i in 1:length(motor.times_s)-1
        for t in range(motor.times_s[i], motor.times_s[i+1]; length=samples+1)
            if net(t) > 0
                lo, hi = previous, t
                for _ in 1:60
                    mid = (lo + hi) / 2
                    net(mid) > 0 ? (hi = mid) : (lo = mid)
                end
                return hi
            end
            previous = t
        end
    end
    return nothing
end

"""Simulate vertical powered ascent and coast to apogee.
The rocket is a point mass; gravity is constant; aerodynamic drag and wind are
intentionally omitted in Stage 1. `dry_mass_kg` excludes the loaded motor.
A rocket starting at rest is held on the pad until thrust exceeds weight; an
`ArgumentError` is thrown if that never happens.
Returns the DifferentialEquations solution and calculated event/flight metrics.
Units: SI (m, s, kg, N, m/s, m/s²)."""
function simulate_vertical(motor::MotorCurve, cfg::VerticalConfig)
    cfg.dry_mass_kg > 0 || throw(ArgumentError("dry_mass_kg deve ser positivo"))
    cfg.gravity_m_s2 > 0 || throw(ArgumentError("gravity_m_s2 deve ser positivo"))
    cfg.max_time_s > motor.burn_time_s || throw(ArgumentError("max_time_s deve exceder a queima"))
    motor_casing_kg = motor.loaded_mass_kg - motor.propellant_mass_kg
    mass_at(t) = cfg.dry_mass_kg + motor_casing_kg + remaining_propellant(motor, t)
    # Only a rocket at rest is held on the pad; a nonzero initial velocity means it is already moving.
    liftoff_s = 0.0
    if cfg.initial_velocity_m_s == 0
        liftoff_s = liftoff_time(motor, mass_at, cfg.gravity_m_s2)
        liftoff_s === nothing &&
            throw(ArgumentError("O foguete não decola: o empuxo nunca supera o peso"))
    end
    function rhs!(du, u, p, t)
        if t < liftoff_s
            du[1] = 0.0
            du[2] = 0.0
        else
            du[1] = u[2]
            du[2] = thrust_at(motor, t) / mass_at(t) - cfg.gravity_m_s2
        end
        return nothing
    end
    u0 = [cfg.initial_altitude_m, cfg.initial_velocity_m_s]
    prob = ODEProblem(rhs!, u0, (0.0, cfg.max_time_s))
    # Every velocity downcrossing is saved; only one after burnout ends the flight.
    peak_cb = ContinuousCallback(
        (u, t, integrator) -> u[2],
        nothing,
        integrator -> integrator.t >= motor.burn_time_s && terminate!(integrator);
        save_positions = (true, true)
    )
    # Covers a rocket that is already descending when the motor burns out.
    descending_cb = DiscreteCallback(
        (u, t, integrator) -> t >= motor.burn_time_s && u[2] <= 0,
        terminate!
    )
    sol = solve(prob, Tsit5(); reltol=cfg.relative_tolerance,
                abstol=cfg.absolute_tolerance,
                callback=CallbackSet(peak_cb, descending_cb),
                tstops=vcat(motor.times_s, liftoff_s), dense=true)
    apogee_idx = argmax(sol[1, :])
    return (solution=sol,
            burn_time_s=motor.burn_time_s,
            liftoff_time_s=liftoff_s,
            apogee_time_s=sol.t[apogee_idx],
            apogee_altitude_m=sol[1, apogee_idx],
            apogee_velocity_m_s=sol[2, end],
            initial_mass_kg=mass_at(0.0),
            burnout_mass_kg=mass_at(motor.burn_time_s),
            motor_casing_mass_kg=motor_casing_kg,
            dry_mass_kg=cfg.dry_mass_kg,
            gravity_m_s2=cfg.gravity_m_s2)
end

# DifferentialEquations.jl in-place RHS used by the analytic vacuum test.
function vacuum_problem(y0_m::Float64, v0_m_s::Float64, g_m_s2::Float64, t_end_s::Float64)
    p = (gravity_m_s2=g_m_s2,)
    return ODEProblem(vacuum_rhs!, [y0_m, v0_m_s], (0.0, t_end_s), p)
end
