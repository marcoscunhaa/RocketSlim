module RocketSimDashboard
using GLMakie
using RocketSim

"""Open the desktop dashboard for a completed Stage 1 vertical simulation.
The 3D panel renders the current 1D trajectory along Z; it is not a 3D flight model."""
function launch_dashboard(result, motor::MotorCurve; motor_name::AbstractString=motor.designation)
    GLMakie.activate!()
    t = Float64.(result.solution.t)
    h = Float64.(result.solution[1, :])
    v = Float64.(result.solution[2, :])
    thrust = [thrust_at(motor, ti) for ti in t]
    fig = Figure(size=(1480, 1020), backgroundcolor=RGBf(0.035, 0.055, 0.085), fontsize=15)
    Label(fig[1, 1:2], "ROCKETSIM  /  FLIGHT CONTROL", color=:white, fontsize=27, halign=:left)
    Label(fig[2, 1:2], "SIMULAÇÃO VERTICAL  •  MOTOR: $(motor_name)  •  MODELO EDUCACIONAL", color=RGBf(0.55, 0.70, 0.83), fontsize=13, halign=:left)
    style = (; color=:white, fontsize=22, halign=:center, valign=:center, tellwidth=false, tellheight=false)
    Label(fig[3, 1], "APOGEU\n$(round(result.apogee_altitude_m, digits=2)) m"; style...)
    Label(fig[3, 2], "TEMPO ATÉ APOGEU\n$(round(result.apogee_time_s, digits=2)) s"; style...)
    Label(fig[3, 3], "VELOCIDADE MÁXIMA\n$(round(maximum(v), digits=2)) m/s"; style...)
    Label(fig[3, 4], "MASSA INICIAL\n$(round(result.initial_mass_kg, digits=3)) kg"; style...)
    a1 = Axis(fig[4, 1:2], title="ALTITUDE × TEMPO", xlabel="Tempo (s)", ylabel="Altitude (m)", backgroundcolor=RGBf(0.055,0.08,0.12), titlecolor=:white, xlabelcolor=:white, ylabelcolor=:white, xticklabelcolor=:white, yticklabelcolor=:white)
    lines!(a1, t, h, color=RGBf(0.20,0.72,1.0), linewidth=3, label="Altitude")
    vlines!(a1, [result.burn_time_s], color=:orange, linestyle=:dash, label="Fim da queima")
    vlines!(a1, [result.apogee_time_s], color=:tomato, linestyle=:dot, label="Apogeu")
    axislegend(a1, labelcolor=:white)
    a2 = Axis(fig[4, 3:4], title="VELOCIDADE × TEMPO", xlabel="Tempo (s)", ylabel="Velocidade (m/s)", backgroundcolor=RGBf(0.055,0.08,0.12), titlecolor=:white, xlabelcolor=:white, ylabelcolor=:white, xticklabelcolor=:white, yticklabelcolor=:white)
    lines!(a2, t, v, color=RGBf(0.25,0.88,0.62), linewidth=3, label="Velocidade")
    axislegend(a2, labelcolor=:white)
    a3 = Axis3(fig[5, 1:2], title="TRAJETÓRIA 3D — MODELO VERTICAL", xlabel="X (m)", ylabel="Y (m)", zlabel="Altitude (m)")
    lines!(a3, zeros(length(h)), zeros(length(h)), h, color=RGBf(0.20,0.72,1.0), linewidth=5)
    a4 = Axis(fig[5, 3:4], title="EMPUXO × TEMPO", xlabel="Tempo (s)", ylabel="Empuxo (N)", backgroundcolor=RGBf(0.055,0.08,0.12), titlecolor=:white, xlabelcolor=:white, ylabelcolor=:white, xticklabelcolor=:white, yticklabelcolor=:white)
    lines!(a4, t, thrust, color=:orange, linewidth=3, label="Empuxo")
    axislegend(a4, labelcolor=:white)
    Label(fig[6, 1:4], "FÍSICA: ponto de massa 1D • gravidade constante • sem arrasto/vento nesta etapa • SI", color=RGBf(0.55,0.70,0.83), fontsize=12, halign=:left)
    display(fig)
    return fig
end
export launch_dashboard
end
