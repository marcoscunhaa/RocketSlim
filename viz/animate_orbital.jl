# Animated telemetry of an orbital ascent. Needs CairoMakie.
using CairoMakie
using Printf
using RocketSim: R_EARTH

function animate_orbital(path, m; frames::Int=160, framerate::Int=16)
    tel, v = m.telemetry, m.vehicle
    t = tel.time_s
    index = [clamp(searchsortedlast(t, x), 1, length(t)) for x in range(t[1], t[end]; length=frames)]
    k = Observable(1)
    fig = Figure(size=(1400, 820))
    stage(x) = x < m.events.meco_s ? "1º estágio" : tel.thrust_kN[searchsortedfirst(t, x)] == 0 ? "separação" : "2º estágio"
    Label(fig[0, 1:4], @lift(@sprintf("%s · T+%02d:%02d · %s", v["veiculo"]["nome"],
          floor(Int, t[$k] / 60), floor(Int, t[$k] % 60), stage(t[$k]))), fontsize=22, font=:bold)

    function panel(pos, name, values)
        ax = Axis(pos, title=@lift(@sprintf("%s: %.1f", name, values[$k])), xlabel="t (s)")
        lines!(ax, t, values; color=(:gray, 0.25))
        lines!(ax, @lift(Point2f.(t[1:$k], values[1:$k])); linewidth=3)
        scatter!(ax, @lift([Point2f(t[$k], values[$k])]); markersize=10)
        vlines!(ax, [m.events.meco_s]; color=(:orange, 0.7), linestyle=:dot)
    end
    panel(fig[1, 1], "Altitude (km)", tel.altitude_km)
    panel(fig[1, 2], "Velocidade inercial (m/s)", tel.inertial_speed_m_s)
    panel(fig[1, 3], "Aceleração (g)", tel.acceleration_g)
    panel(fig[2, 1], "Empuxo (kN)", tel.thrust_kN)
    panel(fig[2, 2], "Pressão dinâmica (kPa)", tel.dynamic_pressure_kPa)
    panel(fig[2, 3], "Calor no nariz (kW/m²)", tel.heat_flux_kW_m2)
    panel(fig[3, 1], "Massa (kg)", tel.mass_kg)

    fuel = Axis(fig[3, 2], title=@lift(@sprintf("Propelente: 1º %.0f %% · 2º %.0f %%", tel.propellant1_pct[$k], tel.propellant2_pct[$k])),
                xticks=(1:2, ["1º estágio", "2º estágio"]))
    barplot!(fuel, 1:2, @lift([tel.propellant1_pct[$k], tel.propellant2_pct[$k]]); color=[:seagreen, :steelblue])
    ylims!(fuel, 0, 105)

    path_ax = Axis(fig[3, 3], title=@lift(@sprintf("Perfil: %.0f km de distância", tel.downrange_km[$k])),
                   xlabel="distância (km)", ylabel="altitude (km)")
    lines!(path_ax, tel.downrange_km, tel.altitude_km; color=(:gray, 0.25))
    lines!(path_ax, @lift(Point2f.(tel.downrange_km[1:$k], tel.altitude_km[1:$k])); linewidth=3)
    scatter!(path_ax, @lift([Point2f(tel.downrange_km[$k], tel.altitude_km[$k])]); color=:red, markersize=12)

    globe = Axis(fig[1:3, 4], title="Visto do polo (inercial)", aspect=DataAspect())
    hidedecorations!(globe)
    R = R_EARTH / 1000
    circle(r) = [Point2f(r * cos(a), r * sin(a)) for a in range(0, 2π; length=400)]
    poly!(globe, circle(R); color=:lightsteelblue)
    lines!(globe, circle(R + v["orbita"]["perigeu_km"]); color=:gray, linestyle=:dash)
    lines!(globe, @lift(Point2f.(tel.x_km[1:$k], tel.y_km[1:$k])); color=:orangered, linewidth=4)
    scatter!(globe, @lift([Point2f(tel.x_km[$k], tel.y_km[$k])]); color=:red, markersize=12)
    limits!(globe, -1.15R, 1.15R, -1.15R, 1.15R)
    colsize!(fig.layout, 4, Fixed(330))

    record(i -> (k[] = i), fig, path, index; framerate, px_per_unit=1)
    return path
end
