module RocketSimPlots
using CairoMakie
using RocketSim

"""Export Stage 1 scientific plots. All quantities use SI units."""
function save_stage1_plots(result, motor::MotorCurve; output_dir::AbstractString="results/plots")
    mkpath(output_dir)
    t = Float64.(result.solution.t)
    h = Float64.(result.solution[1, :])
    v = Float64.(result.solution[2, :])
    mass = [result.dry_mass_kg + result.motor_casing_mass_kg + remaining_propellant(motor, ti) for ti in t]
    thrust = [thrust_at(motor, ti) for ti in t]
    weight = mass .* result.gravity_m_s2
    # On the pad the rocket is held, so its acceleration is zero.
    acceleration = [ti < result.liftoff_time_s ? 0.0 : thrust[i] / mass[i] - result.gravity_m_s2
                    for (i, ti) in enumerate(t)]

    f1 = Figure(size=(1200, 720))
    a1 = Axis(f1[1, 1], title="RocketSim — Altitude por tempo", xlabel="Tempo (s)", ylabel="Altitude (m)")
    lines!(a1, t, h, linewidth=3, color=:dodgerblue, label="Altitude")
    vlines!(a1, [result.burn_time_s], color=:darkorange, linestyle=:dash, label="Fim da queima")
    vlines!(a1, [result.apogee_time_s], color=:firebrick, linestyle=:dot, label="Apogeu")
    axislegend(a1)
    save(joinpath(output_dir, "altitude_tempo.png"), f1)

    f2 = Figure(size=(1200, 720))
    a2 = Axis(f2[1, 1], title="RocketSim — Velocidade", xlabel="Tempo (s)", ylabel="Velocidade (m/s)")
    lines!(a2, t, v, linewidth=3, color=:seagreen, label="Velocidade")
    axislegend(a2)
    save(joinpath(output_dir, "velocidade_tempo.png"), f2)

    f3 = Figure(size=(1200, 720))
    a3 = Axis(f3[1, 1], title="RocketSim — Aceleração", xlabel="Tempo (s)", ylabel="Aceleração (m/s²)")
    lines!(a3, t, acceleration, linewidth=3, color=:darkorange, label="Aceleração")
    axislegend(a3)
    save(joinpath(output_dir, "aceleracao_tempo.png"), f3)

    f4 = Figure(size=(1200, 720))
    a4 = Axis(f4[1, 1], title="RocketSim — Forças longitudinais", xlabel="Tempo (s)", ylabel="Força (N)")
    lines!(a4, t, thrust, linewidth=3, color=:dodgerblue, label="Empuxo")
    lines!(a4, t, weight, linewidth=3, color=:firebrick, label="Peso")
    axislegend(a4)
    save(joinpath(output_dir, "forcas_tempo.png"), f4)
    return [joinpath(output_dir, n) for n in ("altitude_tempo.png", "velocidade_tempo.png", "aceleracao_tempo.png", "forcas_tempo.png")]
end
export save_stage1_plots
end
