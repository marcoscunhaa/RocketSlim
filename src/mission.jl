# Full mission (ascent + parachute descent), telemetry, checks and report.

const G0 = 9.80665

"""
    fly_mission(card; atmosphere=standard_atmosphere(), dt=0.02)

Ascent with `simulate_flight` and build-up drag, then descent under a parachute
opened at apogee. Returns telemetry vectors, key events and safety checks.
"""
function fly_mission(card::LaunchCard; atmosphere::Atmosphere=standard_atmosphere(), dt::Real=0.02)
    motor = card.motor
    cfg = VerticalConfig(dry_mass_kg=card.dry_mass_kg, max_time_s=600.0)
    cd(speed, air) = drag_coefficient_at(card, speed, air)
    up = simulate_flight(motor, cfg; atmosphere, diameter_m=card.body_diameter_m,
                         drag_coefficient=cd, rail_length_m=card.rail_length_m)

    # Descent: the parachute only drags; terminal velocity and wind drift emerge from it.
    mass = card.dry_mass_kg + up.motor_casing_mass_kg
    chute_area = π * card.chute_diameter_m^2 / 4
    function fall!(du, u, p, t)
        air = air_at(atmosphere, atmosphere.site_elevation_m + u[3])
        rx, ry, rz = u[4] - air.wind_east_m_s, u[5] - air.wind_north_m_s, u[6]
        k = 0.5 * air.density_kg_m3 * sqrt(rx^2 + ry^2 + rz^2) * card.chute_cd * chute_area / mass
        du[1], du[2], du[3] = u[4], u[5], u[6]
        du[4], du[5], du[6] = -k*rx, -k*ry, -k*rz - G0
    end
    t_top = up.apogee_time_s
    landed = ContinuousCallback((u, t, i) -> u[3], nothing, terminate!)
    down = solve(ODEProblem(fall!, up.solution(t_top), (t_top, t_top + 3600.0)), Tsit5();
                 callback=landed, reltol=1e-7, abstol=1e-9, dtmax=0.5)
    t_end = down.t[end]

    t = sort!(unique!(vcat(collect(0.0:dt:t_end), up.liftoff_time_s, motor.burn_time_s, t_top, t_end)))
    n = length(t)
    col() = zeros(n)
    east, north, alt, speed, vz, accel, thrust, mass_t, propellant = (col() for _ in 1:9)
    mach, q, pressure, temperature, wind, skin, cds, flutter = (col() for _ in 1:8)
    material = MATERIALS[card.body_material]
    heat_capacity = material.density * card.wall_thickness_m * material.heat_J_kgK  # per m²
    x_station = card.nose_length_m
    for (i, ti) in enumerate(t)
        rising = ti <= t_top
        sol = rising ? up.solution : down
        u = sol(ti)
        du = sol(ti, Val{1})
        air = air_at(atmosphere, atmosphere.site_elevation_m + u[3])
        rx, ry = u[4] - air.wind_east_m_s, u[5] - air.wind_north_m_s
        airspeed = sqrt(rx^2 + ry^2 + u[6]^2)
        east[i], north[i], alt[i], vz[i] = u[1], u[2], u[3], u[6]
        speed[i] = sqrt(u[4]^2 + u[5]^2 + u[6]^2)
        accel[i] = ti < up.liftoff_time_s ? 0.0 : sqrt(du[4]^2 + du[5]^2 + du[6]^2)
        thrust[i] = thrust_at(motor, ti)
        propellant[i] = remaining_propellant(motor, ti)
        mass_t[i] = card.dry_mass_kg + up.motor_casing_mass_kg + propellant[i]
        mach[i] = airspeed / speed_of_sound(air.temperature_K)
        q[i] = 0.5 * air.density_kg_m3 * airspeed^2
        pressure[i] = air.pressure_Pa
        temperature[i] = air.temperature_K - 273.15
        wind[i] = hypot(air.wind_east_m_s, air.wind_north_m_s)
        cds[i] = rising ? cd(airspeed, air) : card.chute_cd
        flutter[i] = flutter_speed(card, air)
        # Lumped thin wall, exact update for constant h and Tr over the step.
        if i == 1
            skin[i] = temperature[i]
        else
            h = convection_coefficient(max(airspeed, 0.1), air, x_station)
            Tr = recovery_temperature(air.temperature_K, mach[i]) - 273.15
            skin[i] = Tr + (skin[i-1] - Tr) * exp(-h * (ti - t[i-1]) / heat_capacity)
        end
    end

    telemetry = (; time_s=t, east_m=east, north_m=north, altitude_m=alt, speed_m_s=speed,
                 vertical_speed_m_s=vz, acceleration_m_s2=accel, thrust_N=thrust, mass_kg=mass_t,
                 propellant_kg=propellant, mach, dynamic_pressure_Pa=q, air_pressure_Pa=pressure,
                 air_temperature_C=temperature, wind_m_s=wind, skin_temperature_C=skin,
                 drag_coefficient=cds)

    ascent = findall(<=(t_top), t)
    at_max(v) = ascent[argmax(v[ascent])]
    rail = findfirst(i -> alt[i] >= card.rail_length_m, ascent)
    rail_speed = rail === nothing ? 0.0 : speed[rail]
    i_q, i_v = at_max(q), at_max(speed)
    margin = stability(card).margin_cal
    mean_thrust = motor.cumulative_impulse_Ns[end] / motor.burn_time_s
    thrust_weight = mean_thrust / (up.initial_mass_kg * G0)
    flutter_ratio = minimum(flutter[i] / max(speed[i], 0.1) for i in ascent)

    events = [("Decolagem", up.liftoff_time_s), ("Saída do trilho", rail === nothing ? NaN : t[rail]),
              ("Max-Q", t[i_q]), ("Fim da queima", motor.burn_time_s),
              ("Apogeu / paraquedas", t_top), ("Pouso", t_end)]
    summary = (; apogee_m=up.apogee_altitude_m, max_speed_m_s=speed[i_v], max_mach=maximum(mach[ascent]),
               max_q_Pa=q[i_q], max_accel_g=maximum(accel[ascent]) / G0, rail_speed_m_s=rail_speed,
               thrust_to_weight=thrust_weight, margin_cal=margin, flutter_ratio,
               max_skin_C=maximum(skin), landing_speed_m_s=abs(vz[end]),
               landing_distance_m=hypot(east[end], north[end]), ground_wind_m_s=wind[1],
               total_impulse_Ns=motor.cumulative_impulse_Ns[end],
               specific_impulse_s=motor.cumulative_impulse_Ns[end] / (motor.propellant_mass_kg * G0),
               flight_time_s=t_end)

    # (name, passed, detail). Limits: NAR safety code for wind and T/W; the rest are common practice.
    checks = [
        ("Vento no solo ≤ 8,9 m/s (NAR)", wind[1] <= 8.9, "$(round(wind[1]; digits=1)) m/s"),
        ("Empuxo médio / peso ≥ 3 (NAR)", thrust_weight >= 3, "$(round(thrust_weight; digits=1))"),
        ("Velocidade na saída do trilho ≥ 15 m/s", rail_speed >= 15, "$(round(rail_speed; digits=1)) m/s"),
        ("Margem estática entre 1 e 2,5 calibres", 1 <= margin <= 2.5, "$(round(margin; digits=2)) cal"),
        ("Velocidade de flutter ≥ 1,25 × velocidade", flutter_ratio >= 1.25, "razão mínima $(round(flutter_ratio; digits=1))"),
        ("Temperatura da parede abaixo do limite", summary.max_skin_C < material.max_temp_C,
         "$(round(summary.max_skin_C; digits=1)) °C de $(material.max_temp_C) °C"),
        ("Velocidade de pouso ≤ 7 m/s", summary.landing_speed_m_s <= 7, "$(round(summary.landing_speed_m_s; digits=1)) m/s"),
        ("Dentro da validade do arrasto (Mach < 0,9)", summary.max_mach < 0.9, "Mach $(round(summary.max_mach; digits=2))"),
    ]
    return (; card, atmosphere, telemetry, events, summary, checks)
end

function write_telemetry(path, mission)
    tel = mission.telemetry
    open(path, "w") do io
        println(io, join(keys(tel), ','))
        for i in eachindex(tel.time_s)
            println(io, join((v[i] for v in tel), ','))
        end
    end
    return path
end

"""Markdown report of a mission."""
function mission_report(m)
    s, c, io = m.summary, m.card, IOBuffer()
    r(x; d=1) = round(x; digits=d)
    println(io, "# Análise de voo: $(c.name)\n\nAtmosfera: $(m.atmosphere.label)\n")
    println(io, "**Geometria:** nariz $(c.nose_shape) de $(c.nose_length_m) m, corpo de $(c.body_length_m) m × $(c.body_diameter_m) m, $(c.fin_count) aletas. CP a $(r(stability(c).cp_m; d=3)) m e CG a $(c.cg_m) m do bico.\n")
    println(io, "| Grandeza | Valor |\n|---|---|")
    for (k, v) in ("Apogeu" => "$(r(s.apogee_m)) m", "Velocidade máxima" => "$(r(s.max_speed_m_s)) m/s (Mach $(r(s.max_mach; d=2)))",
                   "Max-Q" => "$(r(s.max_q_Pa / 1000; d=2)) kPa", "Aceleração máxima" => "$(r(s.max_accel_g)) g",
                   "Impulso total / Isp" => "$(r(s.total_impulse_Ns)) N·s / $(r(s.specific_impulse_s)) s",
                   "Tempo de voo" => "$(r(s.flight_time_s)) s", "Pouso a" => "$(r(s.landing_distance_m; d=0)) m da rampa")
        println(io, "| $k | $v |")
    end
    println(io, "\n## Eventos\n")
    foreach(((n, t),) -> println(io, "- $n: $(r(t; d=2)) s"), m.events)
    println(io, "\n## Verificações\n")
    foreach(((n, ok, d),) -> println(io, "- $(ok ? "✅" : "❌") $n: $d"), m.checks)
    passed = all(x -> x[2], m.checks)
    println(io, "\n**Resultado:** ", passed ? "todas as verificações passaram." : "há verificações reprovadas.",
            " Isto é uma estimativa de um modelo simplificado, não uma autorização de lançamento.")
    return String(take!(io))
end
