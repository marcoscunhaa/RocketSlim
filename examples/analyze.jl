# Uso: julia --project=. examples/analyze.jl [ficha.toml] [--locais] [--horas=N] [--vento=M_S]
# --vento: vento constante de oeste na atmosfera padrão, para testar sem internet.
using RocketSim
include(joinpath(@__DIR__, "..", "viz", "animate.jl"))

function main(args)
    root = normpath(joinpath(@__DIR__, ".."))
    files = filter(a -> !startswith(a, "--"), args)
    card = load_card(isempty(files) ? joinpath(root, "data", "cards", "exemplo.toml") : files[1])
    h = findfirst(startswith("--horas="), args)
    hours_ahead = h === nothing ? 0 : parse(Int, split(args[h], '=')[2])

    atmosphere = standard_atmosphere()
    v = findfirst(startswith("--vento="), args)
    if v !== nothing
        speed = parse(Float64, split(args[v], '=')[2])
        b = atmosphere
        atmosphere = Atmosphere(b.altitude_m, b.temperature_K, b.pressure_Pa,
                                fill(speed, length(b.altitude_m)), b.wind_north_m_s, 0.0,
                                "atmosfera padrão + vento manual de $speed m/s de oeste")
    end
    if "--locais" in args
        ranked, failed = rank_sites(card; hours_ahead)
        println("\nLocais, do melhor para o pior, pelo tempo previsto:")
        for (i, r) in enumerate(ranked)
            s = r.mission.summary
            println("$i. $(r.site.name): $(r.passed)/$(length(r.mission.checks)) verificações, vento ",
                    round(s.ground_wind_m_s; digits=1), " m/s, pouso a ", round(Int, s.landing_distance_m), " m")
        end
        foreach(((site, why),) -> println("Sem dados para $(site.name): $why"), failed)
        println("Confirme autorização de espaço aéreo e do terreno antes de qualquer lançamento.\n")
        isempty(ranked) || (atmosphere = first(ranked).mission.atmosphere)
    elseif v === nothing && card.latitude !== nothing && card.longitude !== nothing
        atmosphere = fetch_openmeteo(card.latitude, card.longitude; hours_ahead)
    end

    mission = fly_mission(card; atmosphere)
    out = mkpath(joinpath(root, "results", "analise"))
    write_telemetry(joinpath(out, "telemetria.csv"), mission)
    report = mission_report(mission)
    write(joinpath(out, "relatorio.md"), report)
    println(report)
    println("Gerando o GIF…")
    animate_mission(joinpath(out, "telemetria.gif"), mission)
    println("Arquivos em $out")
end

main(ARGS)
