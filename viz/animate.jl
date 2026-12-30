# Telemetry dashboard animated to GIF. Needs CairoMakie.
using CairoMakie
using Printf

"""Animate a mission: rocket drawn from the card, propellant and live telemetry plots."""
function animate_mission(path, m; frames::Int=150, framerate::Int=15)
    tel, c, s = m.telemetry, m.card, m.summary
    t = tel.time_s
    t_top = m.events[5][2]
    # Two thirds of the frames go to the ascent, where things change fast.
    n_up = 2 * frames ÷ 3
    times = vcat(range(0, t_top; length=n_up), range(t_top, t[end]; length=frames - n_up + 1)[2:end])
    index = [clamp(searchsortedlast(t, x), 1, length(t)) for x in times]
    k = Observable(1)

    fig = Figure(size=(1280, 760))
    title = @lift(@sprintf("%s · t = %.1f s · %s", c.name, t[$k], t[$k] < c.motor.burn_time_s ? "motor aceso" :
                  t[$k] <= t_top ? "voo balístico" : "paraquedas"))
    Label(fig[0, 1:4], title, fontsize=22, font=:bold)

    # Rocket silhouette, to scale, coloured by the wall temperature.
    L, r, ln = c.nose_length_m + c.body_length_m, c.body_diameter_m / 2, c.nose_length_m
    rocket = Axis(fig[1:2, 1], title="Estrutura", aspect=DataAspect())
    hidedecorations!(rocket); hidespines!(rocket)
    hot = maximum(tel.skin_temperature_C)
    cold = minimum(tel.skin_temperature_C)
    colour = @lift(tel.skin_temperature_C[$k])
    nose_x = [ r * sqrt(y / ln) for y in range(0, ln; length=30) ]
    nose_y = [ L - y for y in range(0, ln; length=30) ]
    body = Point2f.(vcat(nose_x, r, -r, reverse(-nose_x)), vcat(nose_y, 0, 0, reverse(nose_y)))
    range_T = (cold, max(hot, cold + 1))
    poly!(rocket, body; color=colour, colormap=:plasma, colorrange=range_T, strokewidth=1.5)
    base = L - c.fin_position_m
    for side in (-1, 1)
        poly!(rocket, Point2f[(side*r, base), (side*(r + c.fin_span_m), base - c.fin_sweep_m),
                              (side*(r + c.fin_span_m), base - c.fin_sweep_m - c.fin_tip_m), (side*r, base - c.fin_root_m)];
              color=:gray60, strokewidth=1)
    end
    flame = @lift(begin
        len = 0.5 * L * tel.thrust_N[$k] / max(maximum(tel.thrust_N), 1)
        Point2f[(-0.7r, 0), (0.7r, 0), (0, -len)]
    end)
    poly!(rocket, flame; color=:orange)
    cp = stability(c).cp_m
    scatter!(rocket, [0, 0], [L - c.cg_m, L - cp]; color=[:black, :red], markersize=14)
    text!(rocket, [r, r], [L - c.cg_m, L - cp]; text=["  CG", "  CP"], align=(:left, :center))
    limits!(rocket, -(r + c.fin_span_m) * 1.6, (r + c.fin_span_m) * 1.6, -0.55L, 1.05L)
    Colorbar(fig[3, 1]; colormap=:plasma, limits=range_T, vertical=false, label="Parede (°C)")

    fuel = Axis(fig[4, 1], title=@lift(@sprintf("Propelente: %.0f %%", 100 * tel.propellant_kg[$k] / c.motor.propellant_mass_kg)))
    barplot!(fuel, [1], @lift([tel.propellant_kg[$k]]); direction=:x, color=:seagreen)
    xlims!(fuel, 0, c.motor.propellant_mass_kg); hideydecorations!(fuel)

    # Zoom on the ascent, then show the whole flight once the parachute is open.
    window = @lift((-0.02, 1.05) .* (t[$k] <= t_top ? t_top : t[end]))
    function panel(pos, name, values)
        ax = Axis(pos, title=@lift(@sprintf("%s: %.1f", name, values[$k])), xlabel="t (s)")
        on(w -> xlims!(ax, w...), window; update=true)
        lines!(ax, t, values; color=(:gray, 0.25))
        lines!(ax, @lift(Point2f.(t[1:$k], values[1:$k])); linewidth=3)
        scatter!(ax, @lift([Point2f(t[$k], values[$k])]); markersize=10)
        return ax
    end
    panel(fig[1, 2], "Altitude (m)", tel.altitude_m)
    panel(fig[1, 3], "Velocidade (m/s)", tel.speed_m_s)
    panel(fig[1, 4], "Aceleração (m/s²)", tel.acceleration_m_s2)
    panel(fig[2, 2], "Empuxo (N)", tel.thrust_N)
    panel(fig[2, 3], "Pressão dinâmica (kPa)", tel.dynamic_pressure_Pa ./ 1000)
    panel(fig[2, 4], "Pressão do ar (kPa)", tel.air_pressure_Pa ./ 1000)
    panel(fig[3:4, 2], "Temperatura da parede (°C)", tel.skin_temperature_C)
    panel(fig[3:4, 3], "Massa (kg)", tel.mass_kg)
    drift = Axis(fig[3:4, 4], title="Trajetória (m)", xlabel="deslocamento (+ rumo ao pouso)", ylabel="altitude")
    # Signed distance along the launch→landing direction, so upwind flight shows as negative.
    landing = hypot(tel.east_m[end], tel.north_m[end])
    ue, un = landing > 1e-6 ? (tel.east_m[end], tel.north_m[end]) ./ landing : (1.0, 0.0)
    distance = tel.east_m .* ue .+ tel.north_m .* un
    lines!(drift, distance, tel.altitude_m; color=(:gray, 0.25))
    lines!(drift, @lift(Point2f.(distance[1:$k], tel.altitude_m[1:$k])); linewidth=3)
    scatter!(drift, @lift([Point2f(distance[$k], tel.altitude_m[$k])]); markersize=12, color=:red)
    colsize!(fig.layout, 1, Fixed(260))

    record(i -> (k[] = i), fig, path, index; framerate, px_per_unit=1)
    return path
end
