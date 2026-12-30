# Two-stage ascent to orbit in the orbital plane, spherical rotating Earth.
# References in docs/MODELOS.md.

const MU_EARTH = 3.986004418e14
const R_EARTH = 6_378_137.0
const OMEGA_EARTH = 7.2921159e-5

# U.S. Standard Atmosphere 1976 above 20 km: altitude (m), density (kg/m³), pressure (Pa).
const USSA_HIGH = (
    h   = [20e3, 30e3, 40e3, 50e3, 60e3, 70e3, 80e3, 90e3, 100e3, 120e3, 150e3, 200e3, 300e3, 500e3, 1000e3],
    rho = [8.891e-2, 1.841e-2, 3.996e-3, 1.027e-3, 3.097e-4, 8.283e-5, 1.846e-5, 3.416e-6, 5.604e-7, 2.222e-8, 2.076e-9, 2.541e-10, 1.916e-11, 5.215e-13, 3.561e-15],
    p   = [5529.0, 1197.0, 287.1, 79.78, 21.96, 5.221, 1.052, 0.1836, 3.201e-2, 2.538e-3, 4.542e-4, 8.474e-5, 8.770e-6, 3.024e-7, 7.514e-9])

"""Density, pressure and speed of sound at altitude `h` (m) from the standard atmosphere."""
function ussa(h)
    if h <= 20_000
        T = h <= 11_000 ? 288.15 - 0.0065h : 216.65
        p = h <= 11_000 ? 101_325 * (T / 288.15)^5.25588 :
            22_632.1 * exp(-9.80665 * (h - 11_000) / (R_AIR * 216.65))
        return (rho=p / (R_AIR * T), p=p, a=speed_of_sound(T))
    end
    q = min(h, USSA_HIGH.h[end])
    return (rho=exp(interpolate(USSA_HIGH.h, log.(USSA_HIGH.rho), q)),
            p=exp(interpolate(USSA_HIGH.h, log.(USSA_HIGH.p), q)), a=295.0)
end

# Assumed drag curve of a slender launcher versus Mach number (typical shape, not Falcon data).
const CD_MACH = ([0.0, 0.6, 0.9, 1.1, 1.5, 2.0, 3.0, 5.0, 10.0],
                 [0.30, 0.30, 0.40, 0.55, 0.45, 0.38, 0.28, 0.23, 0.22])

"""Read a vehicle file (see `data/veiculos/`)."""
function load_vehicle(path)
    v = TOML.parsefile(path)
    for k in ("veiculo", "estagio", "orbita", "local")
        haskey(v, k) || throw(ArgumentError("Arquivo de veículo sem a seção [$k]"))
    end
    length(v["estagio"]) == 2 || throw(ArgumentError("O modelo atual exige exatamente 2 estágios"))
    return v
end

"""Perigee and apogee altitude (m) of the orbit through position `r` with velocity `v`."""
function orbit_apsides(x, y, vx, vy)
    r = hypot(x, y)
    energy = (vx^2 + vy^2) / 2 - MU_EARTH / r
    energy >= 0 && return (perigee_m=Inf, apogee_m=Inf)
    a = -MU_EARTH / 2energy
    h = x*vy - y*vx
    e = sqrt(max(0.0, 1 + 2energy * h^2 / MU_EARTH^2))
    return (perigee_m=a*(1 - e) - R_EARTH, apogee_m=a*(1 + e) - R_EARTH)
end

# State [x, y, vx, vy, m]; launch at (0, R), flying east towards +x.
function local_frame(u)
    r = hypot(u[1], u[2])
    up = (u[1] / r, u[2] / r)
    return r, up, (up[2], -up[1])
end

"""
Integrate the ascent for steering parameters `(kick_deg, a, b)`: a pitch kick followed
by a gravity turn in stage 1, then linear tangent steering `tan(pitch) = a + b·τ` in stage 2.
Stage 2 cuts off when the orbital energy of the target orbit is reached.
"""
function ascent(v, kick_deg, a, b; wind_east=h -> 0.0, air_model=ussa, dense=false)
    veh, (s1, s2), orbit = v["veiculo"], v["estagio"], v["orbita"]
    g0 = 9.80665
    mdot1 = s1["propelente_kg"] / s1["queima_s"]
    vac1 = mdot1 * g0 * s1["isp_vacuo_s"]
    exit_area = (vac1 - s1["empuxo_nivel_mar_N"]) / 101_325
    exit_area >= 0 || throw(ArgumentError("Empuxo ao nível do mar maior que no vácuo: confira Isp, propelente e queima"))
    mdot2 = s2["empuxo_vacuo_N"] / (g0 * s2["isp_vacuo_s"])
    meco = s1["queima_s"]
    ignition = meco + s2["ignicao_apos_meco_s"]
    burnout2 = ignition + s2["propelente_kg"] / mdot2
    fairing_t = veh["ejecao_coifa_s"]
    area = π * veh["diametro_m"]^2 / 4
    upper = s2["massa_seca_kg"] + s2["propelente_kg"] + veh["massa_carga_kg"] + veh["massa_coifa_kg"]
    m0 = s1["massa_seca_kg"] + s1["propelente_kg"] + upper
    target_a = R_EARTH + 500 * (orbit["perigeu_km"] + orbit["apogeu_km"])
    target_energy = -MU_EARTH / 2target_a

    function relative(u)
        r, up, east = local_frame(u)
        h = r - R_EARTH
        spin = OMEGA_EARTH * cosd(v["local"]["latitude"])
        wind = wind_east(h)
        rvx = u[3] - spin * u[2] - wind * east[1]
        rvy = u[4] + spin * u[1] - wind * east[2]
        return h, up, east, rvx, rvy, hypot(rvx, rvy)
    end
    # Thrust magnitude, direction and mass flow of the current phase (0 = coast).
    function propulsion(u, t, phase)
        h, up, east, rvx, rvy, speed = relative(u)
        if phase == 1
            thrust = vac1 - exit_area * air_model(h).p
            if t < 6.0
                dir = up
            elseif t < 20.0 || speed < 1
                θ = deg2rad(kick_deg * min(1.0, (t - 6.0) / 6.0))
                dir = (up[1]*cos(θ) + east[1]*sin(θ), up[2]*cos(θ) + east[2]*sin(θ))
            else
                dir = (rvx / speed, rvy / speed)
            end
            return thrust, dir, mdot1
        elseif phase == 3
            β = atan(a + b * (t - ignition))
            return s2["empuxo_vacuo_N"], (east[1]*cos(β) + up[1]*sin(β), east[2]*cos(β) + up[2]*sin(β)), mdot2
        end
        return 0.0, up, 0.0
    end
    function rhs!(du, u, phase, t)
        h, up, east, rvx, rvy, speed = relative(u)
        air = air_model(max(h, 0.0))
        thrust, dir, flow = propulsion(u, t, phase)
        cd = interpolate(CD_MACH..., speed / air.a)
        drag = 0.5 * air.rho * speed * cd * area
        r = hypot(u[1], u[2])
        du[1], du[2] = u[3], u[4]
        du[3] = -MU_EARTH * u[1] / r^3 + (thrust * dir[1] - drag * rvx) / u[5]
        du[4] = -MU_EARTH * u[2] / r^3 + (thrust * dir[2] - drag * rvy) / u[5]
        du[5] = -flow
        return nothing
    end

    spin0 = OMEGA_EARTH * cosd(v["local"]["latitude"]) * R_EARTH
    u = [0.0, R_EARTH, spin0, 0.0, m0]
    segments = []
    cutoff = false
    crash = ContinuousCallback((u, t, i) -> t < 10 ? one(eltype(u)) : hypot(u[1], u[2]) - R_EARTH + 1.0, nothing, terminate!)
    energy = ContinuousCallback((u, t, i) -> (u[3]^2 + u[4]^2)/2 - MU_EARTH/hypot(u[1], u[2]) - target_energy,
                                i -> (cutoff = true; terminate!(i)), nothing)
    breaks = sort!([0.0, 6.0, 12.0, 20.0, meco, ignition, fairing_t, burnout2])
    for (t0, t1) in zip(breaks[1:end-1], breaks[2:end])
        t1 > t0 || continue
        phase = t0 < meco ? 1 : t0 < ignition ? 2 : 3
        t0 == meco && (u[5] -= s1["massa_seca_kg"])
        t0 == fairing_t && (u[5] -= veh["massa_coifa_kg"])
        sol = solve(ODEProblem(rhs!, copy(u), (t0, t1), phase), Tsit5(); reltol=1e-8, abstol=1e-8,
                    callback=phase == 3 ? CallbackSet(crash, energy) : crash, dense,
                    save_everystep=dense)
        push!(segments, (sol=sol, phase=phase))
        u = copy(sol.u[end])
        (cutoff || sol.t[end] < t1 - 1e-6) && break
    end
    return (; segments, state=u, t_end=segments[end].sol.t[end], cutoff, meco, ignition, m0,
            relative, propulsion, air_model, target_energy)
end

"""Find the steering that injects at perigee with zero radial speed (Nelder–Mead)."""
function solve_guidance(v; wind_east=h -> 0.0, air_model=ussa, iterations=600)
    target_h = 1000 * v["orbita"]["perigeu_km"]
    s2 = v["estagio"][2]
    function cost(p)
        f = ascent(v, p...; wind_east, air_model)
        x, y, vx, vy, m = f.state
        r = hypot(x, y)
        h, vr = r - R_EARTH, (x*vx + y*vy) / r
        deficit = max(0.0, f.target_energy - ((vx^2 + vy^2)/2 - MU_EARTH/r))
        dry = s2["massa_seca_kg"] + v["veiculo"]["massa_carga_kg"]
        return ((h - target_h) / 2e4)^2 + (vr / 20)^2 + (f.cutoff ? 0.0 : 1e3 + deficit / 1e4) -
               0.01 * (m - dry) / s2["propelente_kg"]
    end
    function nelder_mead(start, step)
        pts = [copy(start)]
        for i in 1:3
            p = copy(start); p[i] += step[i]; push!(pts, p)
        end
        val = cost.(pts)
        for _ in 1:iterations
            o = sortperm(val); pts, val = pts[o], val[o]
            maximum(abs.(val .- val[1])) < 1e-6 && break
            c = sum(pts[1:3]) / 3
            xr = c + (c - pts[4]); fr = cost(xr)
            if fr < val[1]
                xe = c + 2(c - pts[4]); fe = cost(xe)
                pts[4], val[4] = fe < fr ? (xe, fe) : (xr, fr)
            elseif fr < val[3]
                pts[4], val[4] = xr, fr
            else
                xc = c + 0.5(pts[4] - c); fc = cost(xc)
                if fc < val[4]
                    pts[4], val[4] = xc, fc
                else
                    for i in 2:4
                        pts[i] = pts[1] + 0.5(pts[i] - pts[1]); val[i] = cost(pts[i])
                    end
                end
            end
        end
        i = argmin(val)
        return pts[i], val[i]
    end
    starts = [[k, a, -a / 250] for k in (1.0, 3.0, 6.0) for a in (0.2, 0.6)]
    best = starts[argmin(cost.(starts))]
    value = Inf
    for scale in (1.0, 0.3, 0.1)  # restarts avoid a collapsed simplex
        best, value = nelder_mead(best, scale .* [1.0, 0.2, 0.001])
    end
    return best
end

"""
    fly_orbital(vehicle; wind_east)

Solve the guidance, fly the mission and compare it with the real timeline when present.
"""
function fly_orbital(v; wind_east=h -> 0.0, air_model=ussa, dt=0.5)
    p = solve_guidance(v; wind_east, air_model)
    f = ascent(v, p...; wind_east, air_model, dense=true)
    s1, s2 = v["estagio"]
    n_t = Float64[]
    names = (:time_s, :altitude_km, :downrange_km, :speed_m_s, :inertial_speed_m_s, :acceleration_g,
             :thrust_kN, :mass_kg, :dynamic_pressure_kPa, :mach, :heat_flux_kW_m2,
             :propellant1_pct, :propellant2_pct, :x_km, :y_km)
    tel = NamedTuple{names}(Tuple(Float64[] for _ in names))
    spin = OMEGA_EARTH * cosd(v["local"]["latitude"])
    for seg in f.segments
        sol = seg.sol
        times = unique!(vcat(collect(sol.t[1]:dt:sol.t[end]), sol.t[end]))
        for t in times
            !isempty(n_t) && t <= n_t[end] && continue
            push!(n_t, t)
            u = sol(t)
            h, up, east, rvx, rvy, speed = f.relative(u)
            air = f.air_model(max(h, 0.0))
            thrust, dir, flow = f.propulsion(u, t, seg.phase)
            drag = 0.5 * air.rho * speed^2 * interpolate(CD_MACH..., speed / air.a) * π * v["veiculo"]["diametro_m"]^2 / 4
            # Sensed (non-gravitational) acceleration, what an accelerometer reads.
            ax = thrust * dir[1] - drag * (speed > 0 ? rvx / speed : 0.0)
            ay = thrust * dir[2] - drag * (speed > 0 ? rvy / speed : 0.0)
            p1 = seg.phase == 1 ? 100 * (1 - t / f.meco) : 0.0
            p2 = seg.phase == 3 ? 100 * (1 - s2["empuxo_vacuo_N"] / (9.80665 * s2["isp_vacuo_s"]) * (t - f.ignition) / s2["propelente_kg"]) : 100.0
            row = (t, h / 1000, R_EARTH * (atan(u[1], u[2]) - spin * t) / 1000, speed, hypot(u[3], u[4]),
                      hypot(ax, ay) / u[5] / 9.80665, thrust / 1000, u[5], 0.5 * air.rho * speed^2 / 1000, speed / air.a,
                      1.7415e-4 * sqrt(air.rho / v["veiculo"]["raio_nariz_m"]) * speed^3 / 1000,  # Sutton–Graves
                      max(p1, 0.0), p2, u[1] / 1000, u[2] / 1000)
            foreach(push!, values(tel), row)
        end
    end
    first_at(cond) = (i = findfirst(cond, eachindex(tel.time_s)); i === nothing ? NaN : tel.time_s[i])
    orbit = orbit_apsides(f.state[1:4]...)
    events = (mach1_s=first_at(i -> tel.mach[i] >= 1), maxq_s=tel.time_s[argmax(tel.dynamic_pressure_kPa)],
              meco_s=f.meco, linha_100km_s=first_at(i -> tel.altitude_km[i] >= 100), seco_s=f.t_end)
    reached = f.cutoff && orbit.perigee_m > 150e3
    real = get(v, "voo_real", Dict())
    comparison = [(label, real[key], events[Symbol(key)]) for (label, key) in
                  (("Mach 1", "mach1_s"), ("Max-Q", "maxq_s"), ("Linha de 100 km", "linha_100km_s"), ("SECO", "seco_s"))
                  if haskey(real, key)]
    dry2 = s2["massa_seca_kg"] + v["veiculo"]["massa_carga_kg"]
    return (; vehicle=v, telemetry=tel, events, orbit, reached, steering=p, comparison,
            liftoff_mass_kg=f.m0, reserve_kg=f.state[5] - dry2)
end

function orbital_report(m)
    io, t, v = IOBuffer(), m.telemetry, m.vehicle
    r(x, d=1) = round(x; digits=d)
    println(io, "# Análise orbital: $(v["veiculo"]["nome"])\n")
    println(io, "**Resultado:** ", m.reached ? "✅ órbita alcançada" : "❌ órbita não alcançada",
            " — perigeu $(r(m.orbit.perigee_m/1000, 0)) km, apogeu $(r(m.orbit.apogee_m/1000, 0)) km.\n")
    println(io, "| Grandeza | Valor |\n|---|---|")
    println(io, "| Massa na decolagem | $(r(m.liftoff_mass_kg, 0)) kg |")
    println(io, "| Max-Q | $(r(maximum(t.dynamic_pressure_kPa))) kPa |")
    println(io, "| Aceleração máxima | $(r(maximum(t.acceleration_g))) g |")
    println(io, "| Fluxo de calor máximo no nariz | $(r(maximum(t.heat_flux_kW_m2), 0)) kW/m² |")
    println(io, "| Propelente que sobra no 2º estágio | $(r(m.reserve_kg, 0)) kg |\n")
    if !isempty(m.comparison)
        println(io, "## Simulado × voo real\n\n| Evento | Real (s) | Simulado (s) | Diferença |\n|---|---|---|---|")
        for (label, real, sim) in m.comparison
            println(io, "| $label | $(r(real, 0)) | $(r(sim, 0)) | $(r(100*(sim - real)/real, 0)) % |")
        end
        println(io, "\nO MECO ($(r(m.events.meco_s, 0)) s) é dado de entrada e a órbita é o alvo da guiagem: nenhum dos dois conta como validação.")
    end
    return String(take!(io))
end

"""Wind and air model of a weather profile for the orbital ascent; standard above its top."""
function orbital_weather(a::Atmosphere)
    top = a.altitude_m[end] - a.site_elevation_m
    wind(h) = h <= top ? interpolate(a.altitude_m, a.wind_east_m_s, a.site_elevation_m + h) : 0.0
    function air(h)
        h > top && return ussa(h)
        x = air_at(a, a.site_elevation_m + h)
        return (rho=x.density_kg_m3, p=x.pressure_Pa, a=speed_of_sound(x.temperature_K))
    end
    return (wind_east=wind, air_model=air)
end
