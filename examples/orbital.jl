# Uso: julia --project=. examples/orbital.jl [veiculo.toml]
using RocketSim
include(joinpath(@__DIR__, "..", "viz", "animate_orbital.jl"))

function main(args)
    root = normpath(joinpath(@__DIR__, ".."))
    file = isempty(args) ? joinpath(root, "data", "veiculos", "falcon1_voo4.toml") : args[1]
    println("Calculando a guiagem…")
    mission = fly_orbital(load_vehicle(file))
    out = mkpath(joinpath(root, "results", "orbital"))
    tel = mission.telemetry
    open(joinpath(out, "telemetria.csv"), "w") do io
        println(io, join(keys(tel), ','))
        foreach(i -> println(io, join((c[i] for c in tel), ',')), eachindex(tel.time_s))
    end
    report = orbital_report(mission)
    write(joinpath(out, "relatorio.md"), report)
    println(report)
    println("Gerando o GIF…")
    animate_orbital(joinpath(out, "telemetria.gif"), mission)
    println("Arquivos em $out")
end

main(ARGS)
