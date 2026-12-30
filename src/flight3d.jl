"""
    simulate_flight(motor, cfg; atmosphere, diameter_m, drag_coefficient, rail_length_m)

Point-mass 3D ascent to apogee with drag and wind. State: `[x_east, y_north, h, vx, vy, vz]`,
with `h` measured from the launch reference and the air sampled at site elevation + `h`.
The rocket is vertical on the launch rail; after it, thrust follows the air-relative
velocity (ideal weathercocking, no rotational dynamics). `drag_coefficient` is a number
or a function `(airspeed_m_s, air) -> Cd`.
"""
function simulate_flight(motor::MotorCurve, cfg::VerticalConfig;
                         atmosphere::Atmosphere=standard_atmosphere(),
                         diameter_m::Real=0.066, drag_coefficient=0.5,
                         rail_length_m::Real=1.0)
    cfg.dry_mass_kg > 0 || throw(ArgumentError("dry_mass_kg deve ser positivo"))
    cfg.gravity_m_s2 > 0 || throw(ArgumentError("gravity_m_s2 deve ser positivo"))
    cfg.max_time_s > motor.burn_time_s || throw(ArgumentError("max_time_s deve exceder a queima"))
    diameter_m > 0 || throw(ArgumentError("O diâmetro deve ser positivo"))
    drag_coefficient isa Real && drag_coefficient < 0 && throw(ArgumentError("O Cd não pode ser negativo"))
    rail_length_m >= 0 || throw(ArgumentError("O trilho não pode ter comprimento negativo"))

    casing = motor.loaded_mass_kg - motor.propellant_mass_kg
    mass_at(t) = cfg.dry_mass_kg + casing + remaining_propellant(motor, t)
    area = π * diameter_m^2 / 4
    liftoff_s = 0.0
    if cfg.initial_velocity_m_s == 0
        liftoff_s = liftoff_time(motor, mass_at, cfg.gravity_m_s2)
        liftoff_s === nothing &&
            throw(ArgumentError("O foguete não decola: o empuxo nunca supera o peso"))
    end

    function rhs!(du, u, p, t)
        if t < liftoff_s
            fill!(du, 0.0)
            return nothing
        end
        h, vx, vy, vz = u[3], u[4], u[5], u[6]
        air = air_at(atmosphere, atmosphere.site_elevation_m + h)
        rx, ry, rz = vx - air.wind_east_m_s, vy - air.wind_north_m_s, vz
        speed = sqrt(rx^2 + ry^2 + rz^2)
        on_rail = h - cfg.initial_altitude_m < rail_length_m
        dx, dy, dz = on_rail || speed < 1.0 ? (0.0, 0.0, 1.0) : (rx / speed, ry / speed, rz / speed)
        m = mass_at(t)
        thrust = thrust_at(motor, t) / m
        cd = drag_coefficient isa Real ? drag_coefficient : drag_coefficient(speed, air)
        k = 0.5 * air.density_kg_m3 * speed * cd * area / m
        ax = thrust * dx - k * rx
        ay = thrust * dy - k * ry
        az = thrust * dz - k * rz - cfg.gravity_m_s2
        du[1], du[2], du[3] = vx, vy, vz
        du[4], du[5] = on_rail ? (0.0, 0.0) : (ax, ay)
        du[6] = az
        return nothing
    end

    u0 = [0.0, 0.0, cfg.initial_altitude_m, 0.0, 0.0, cfg.initial_velocity_m_s]
    prob = ODEProblem(rhs!, u0, (0.0, cfg.max_time_s))
    peak_cb = ContinuousCallback((u, t, i) -> u[6], nothing,
                                 i -> i.t >= motor.burn_time_s && terminate!(i);
                                 save_positions=(true, true))
    descending_cb = DiscreteCallback((u, t, i) -> t >= motor.burn_time_s && u[6] <= 0, terminate!)
    # dtmax keeps the solver from stepping over wind layers and the rail exit.
    sol = solve(prob, Tsit5(); reltol=cfg.relative_tolerance, abstol=cfg.absolute_tolerance,
                callback=CallbackSet(peak_cb, descending_cb), dtmax=0.05,
                tstops=vcat(motor.times_s, liftoff_s), dense=true)
    top = argmax(sol[3, :])
    return (solution=sol, burn_time_s=motor.burn_time_s, liftoff_time_s=liftoff_s,
            apogee_time_s=sol.t[top], apogee_altitude_m=sol[3, top],
            drift_m=hypot(sol[1, top], sol[2, top]),
            initial_mass_kg=mass_at(0.0), burnout_mass_kg=mass_at(motor.burn_time_s),
            motor_casing_mass_kg=casing, dry_mass_kg=cfg.dry_mass_kg,
            gravity_m_s2=cfg.gravity_m_s2)
end
