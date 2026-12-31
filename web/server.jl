# Local web app: julia --project=. web/server.jl   then open http://127.0.0.1:8050
module RocketSimWeb

using RocketSim, Sockets, Dates, TOML
using RocketSim: JSON

const ROOT = normpath(joinpath(@__DIR__, ".."))
const MAX_BODY = 1_000_000
include(joinpath(ROOT, "viz", "animate.jl"))
include(joinpath(ROOT, "viz", "animate_orbital.jl"))

examples() = Dict("sondagem" => joinpath(ROOT, "data", "cards", "exemplo.toml"),
                  "falcon1" => joinpath(ROOT, "data", "veiculos", "falcon1_voo4.toml"))

clean(x::AbstractFloat) = isfinite(x) ? round(x; sigdigits=6) : nothing
clean(x) = x

# Thin a series so that the page stays light.
thin(v, n=900) = length(v) <= n ? clean.(v) : clean.(v[unique(round.(Int, range(1, length(v); length=n)))])

"""Weather for the card. Never silently replaces missing data: it returns a warning."""
function weather_for(latitude, longitude, when, manual_wind, fetcher)
    standard = standard_atmosphere()
    if manual_wind !== nothing
        n = length(standard.altitude_m)
        atmosphere = Atmosphere(standard.altitude_m, standard.temperature_K, standard.pressure_Pa,
                                fill(manual_wind, n), zeros(n), 0.0, "vento manual de $manual_wind m/s de oeste")
        return atmosphere, ["Clima informado à mão: não representa o dia do lançamento."]
    end
    if latitude === nothing || longitude === nothing || when === nothing
        return standard, ["Sem local e data: usei a atmosfera padrão, sem vento."]
    end
    try
        w = fetcher(latitude, longitude, when)
        warnings = String[]
        w.kind == :arquivo && push!(warnings, "Data passada: previsão arquivada, não é medição.")
        w.kind == :era5 && push!(warnings, "Data anterior a 2022: só há vento perto do solo (ERA5). Acima disso usei a atmosfera padrão sem vento.")
        atmosphere = w.kind == :era5 ? extend_standard(w.atmosphere) : w.atmosphere
        atmosphere.altitude_m[end] < 9000 && w.kind != :era5 &&
            push!(warnings, "O perfil de vento termina em $(round(Int, atmosphere.altitude_m[end])) m.")
        return atmosphere, warnings
    catch err
        err isa InterruptException && rethrow()
        @warn "Falha no clima" exception = err
        why = err isa ArgumentError ? err.msg : "não foi possível acessar o Open-Meteo"
        return standard, ["Clima indisponível ($why). O resultado usa a atmosfera padrão, sem vento."]
    end
end

"""
Date and hour as written in a card: `2027-01-15T09:00`, `15/01/2027 09:00`, `hoje 14:00`
or `amanha 09:00`. A date without hour means 09:00.
"""
function parse_when(value; today::Date=Dates.today())
    s = lowercase(strip(string(value)))
    isempty(s) && return nothing
    invalid() = throw(ArgumentError("Data e hora inválidas: '$s'. Exemplo: 15/01/2027 09:00"))
    m = match(r"^(hoje|amanh[aã]|\d{4}-\d{1,2}-\d{1,2}|\d{1,2}/\d{1,2}/\d{4})(?:(?:\s+|t)(\d{1,2})(?:[:h](\d{2})?)?(?::\d{2}(?:\.\d+)?)?)?$", s)
    m === nothing && invalid()
    day, hour, minute = m.captures
    try
        date = if day == "hoje"
            today
        elseif startswith(day, "amanh")
            today + Day(1)
        elseif '/' in day
            d, mo, y = parse.(Int, split(day, '/'))
            Date(y, mo, d)
        else
            Date(parse.(Int, split(day, '-'))...)
        end
        return DateTime(date) + Hour(parse(Int, something(hour, "9"))) + Minute(parse(Int, something(minute, "0")))
    catch err
        err isa ArgumentError || rethrow()
        invalid()
    end
end

"""Coordinates of a place name: known launch sites first, then the Open-Meteo geocoder."""
function locate(name::AbstractString)
    plain(x) = replace(lowercase(strip(x)), r"[áàâã]" => "a", r"[éê]" => "e", "í" => "i", r"[óôõ]" => "o", "ú" => "u", "ç" => "c")
    wanted = plain(name)
    for site in LAUNCH_SITES
        length(wanted) >= 4 && occursin(wanted, plain(site.name)) &&
            return (site.latitude, site.longitude, site.name)
    end
    query = join(isascii(c) && (isletter(c) || isdigit(c)) ? string(c) :
                 join("%" * uppercase(string(b; base=16, pad=2)) for b in codeunits(string(c))) for c in strip(name))
    buffer = IOBuffer()
    RocketSim.Downloads.download("https://geocoding-api.open-meteo.com/v1/search?name=$query&count=1&language=pt", buffer; timeout=20)
    found = get(JSON.parse(String(take!(buffer))), "results", nothing)
    (found === nothing || isempty(found)) && throw(ArgumentError("Local '$name' não encontrado"))
    r = first(found)
    return (r["latitude"], r["longitude"], "$(r["name"]), $(get(r, "country", ""))")
end

# The motor comes from the upload or from data/motors; never from an arbitrary path.
function sounding_card(dict, motor_text, dir)
    rocket = get(dict, "foguete", Dict())
    if motor_text !== nothing
        write(joinpath(dir, "motor.eng"), motor_text)
        rocket["motor"] = "motor.eng"
    else
        name = basename(string(get(rocket, "motor", "")))
        source = joinpath(ROOT, "data", "motors", name)
        isfile(source) || throw(ArgumentError("Motor '$name' não encontrado. Envie o arquivo .eng junto com a carta"))
        cp(source, joinpath(dir, name))
        rocket["motor"] = name
    end
    path = joinpath(dir, "carta.toml")
    open(io -> TOML.print(io, dict), path, "w")
    return load_card(path; motors_dir=dir)
end

function analyze_sounding(dict, request, fetcher, dir)
    card = sounding_card(dict, request.motor, dir)
    atmosphere, warnings = weather_for(request.latitude, request.longitude, request.when, request.wind, fetcher)
    m = fly_mission(card; atmosphere, dt=0.02)
    calm = fly_mission(card; dt=0.05)
    t, s = m.telemetry, m.summary
    series(label, values) = Dict("label" => label, "v" => thin(values))
    st = stability(card)
    data = Dict(
        "kind" => "sondagem", "name" => card.name, "warnings" => warnings, "weather" => m.atmosphere.label,
        "ok" => all(c -> c[2], m.checks),
        "kpis" => [["Apogeu", "$(round(Int, s.apogee_m)) m"], ["Velocidade máxima", "$(round(Int, s.max_speed_m_s)) m/s"],
                   ["Mach máximo", string(round(s.max_mach; digits=2))], ["Max-Q", "$(round(s.max_q_Pa/1000; digits=1)) kPa"],
                   ["Aceleração máxima", "$(round(s.max_accel_g; digits=1)) g"], ["Pouso a", "$(round(Int, s.landing_distance_m)) m"]],
        "checks" => [Dict("name" => n, "ok" => ok, "detail" => d) for (n, ok, d) in m.checks],
        "events" => [[n, clean(x)] for (n, x) in m.events],
        "effect" => [["Apogeu (m)", clean(calm.summary.apogee_m), clean(s.apogee_m)],
                     ["Max-Q (kPa)", clean(calm.summary.max_q_Pa/1000), clean(s.max_q_Pa/1000)],
                     ["Pouso a (m)", clean(calm.summary.landing_distance_m), clean(s.landing_distance_m)]],
        "time" => thin(t.time_s),
        "series" => [series("Altitude (m)", t.altitude_m), series("Velocidade (m/s)", t.speed_m_s),
                     series("Aceleração (m/s²)", t.acceleration_m_s2), series("Empuxo (N)", t.thrust_N),
                     series("Pressão dinâmica (kPa)", t.dynamic_pressure_Pa ./ 1000),
                     series("Temperatura da parede (°C)", t.skin_temperature_C),
                     series("Massa (kg)", t.mass_kg), series("Vento (m/s)", t.wind_m_s)],
        "map" => Dict("east" => thin(t.east_m), "north" => thin(t.north_m), "altitude" => thin(t.altitude_m)),
        "fuel" => [Dict("label" => "Propelente", "v" => thin(100 .* t.propellant_kg ./ card.motor.propellant_mass_kg))],
        "geometry" => Dict("nose" => card.nose_length_m, "body" => card.body_length_m, "d" => card.body_diameter_m,
                           "root" => card.fin_root_m, "tip" => card.fin_tip_m, "span" => card.fin_span_m,
                           "sweep" => card.fin_sweep_m, "fin" => card.fin_position_m, "cg" => card.cg_m, "cp" => st.cp_m),
        "csv" => csv_text(t))
    return data, path -> animate_mission(path, m)
end

function analyze_orbital(dict, request, fetcher, dir)
    path = joinpath(dir, "veiculo.toml")
    open(io -> TOML.print(io, dict), path, "w")
    v = load_vehicle(path)
    atmosphere, warnings = weather_for(request.latitude, request.longitude, request.when, request.wind, fetcher)
    calm = fly_orbital(v)
    m = fly_orbital(v; orbital_weather(atmosphere)...)
    push!(warnings, "No voo orbital (plano) só o componente leste do vento é considerado.")
    haskey(v, "voo_real") && push!(warnings, "A comparação com o voo real só faz sentido com o local e a data originais da carta.")
    t = m.telemetry
    wind0 = hypot(atmosphere.wind_east_m_s[1], atmosphere.wind_north_m_s[1])
    q = maximum(t.dynamic_pressure_kPa)
    checks = [("Órbita alcançada", m.reached, "$(round(Int, m.orbit.perigee_m/1000)) × $(round(Int, m.orbit.apogee_m/1000)) km"),
              ("Reserva de propelente positiva", m.reserve_kg > 0, "$(round(Int, m.reserve_kg)) kg"),
              ("Max-Q até 50 kPa (critério do programa)", q <= 50, "$(round(q; digits=1)) kPa"),
              ("Vento no solo até 15 m/s (critério do programa)", wind0 <= 15, "$(round(wind0; digits=1)) m/s")]
    series(label, values) = Dict("label" => label, "v" => thin(values))
    events = [["Mach 1", clean(m.events.mach1_s)], ["Max-Q", clean(m.events.maxq_s)], ["MECO", clean(m.events.meco_s)],
              ["100 km", clean(m.events.linha_100km_s)], ["SECO", clean(m.events.seco_s)]]
    data = Dict(
        "kind" => "orbital", "name" => v["veiculo"]["nome"], "warnings" => warnings, "weather" => atmosphere.label,
        "ok" => all(c -> c[2], checks),
        "kpis" => [["Órbita", checks[1][3]], ["Massa na decolagem", "$(round(m.liftoff_mass_kg/1000; digits=1)) t"],
                   ["Max-Q", "$(round(q; digits=1)) kPa"], ["Aceleração máxima", "$(round(maximum(t.acceleration_g); digits=1)) g"],
                   ["Calor no nariz", "$(round(Int, maximum(t.heat_flux_kW_m2))) kW/m²"], ["Reserva", "$(round(Int, m.reserve_kg)) kg"]],
        "checks" => [Dict("name" => n, "ok" => ok, "detail" => d) for (n, ok, d) in checks],
        "events" => events,
        "effect" => [["Max-Q (kPa)", clean(maximum(calm.telemetry.dynamic_pressure_kPa)), clean(q)],
                     ["Reserva (kg)", clean(calm.reserve_kg), clean(m.reserve_kg)],
                     ["SECO (s)", clean(calm.events.seco_s), clean(m.events.seco_s)]],
        "comparison" => [[l, clean(r), clean(x)] for (l, r, x) in m.comparison],
        "time" => thin(t.time_s),
        "series" => [series("Altitude (km)", t.altitude_km), series("Velocidade inercial (m/s)", t.inertial_speed_m_s),
                     series("Aceleração (g)", t.acceleration_g), series("Empuxo (kN)", t.thrust_kN),
                     series("Pressão dinâmica (kPa)", t.dynamic_pressure_kPa), series("Calor no nariz (kW/m²)", t.heat_flux_kW_m2),
                     series("Massa (kg)", t.mass_kg), series("Mach", t.mach)],
        "map" => Dict("x" => thin(t.x_km), "y" => thin(t.y_km), "downrange" => thin(t.downrange_km),
                      "altitude" => thin(t.altitude_km), "perigee" => v["orbita"]["perigeu_km"]),
        "fuel" => [Dict("label" => "1º estágio", "v" => thin(t.propellant1_pct)),
                   Dict("label" => "2º estágio", "v" => thin(t.propellant2_pct))],
        "csv" => csv_text(t))
    return data, path -> animate_orbital(path, m)
end

csv_text(t) = sprint() do io
    println(io, join(keys(t), ','))
    foreach(i -> println(io, join((c[i] for c in t), ',')), eachindex(t.time_s))
end

"""Analyze an uploaded card. Returns the page data and a function that renders the GIF."""
function analyze(body::AbstractDict; fetcher=fetch_weather, locator=locate)
    text = get(body, "card", nothing)
    example = get(body, "example", nothing)
    if example !== nothing
        haskey(examples(), example) || throw(ArgumentError("Exemplo desconhecido"))
        text = read(examples()[example], String)
    end
    text isa AbstractString || throw(ArgumentError("Envie a carta de lançamento (.toml)"))
    dict = try
        TOML.parse(text)
    catch
        throw(ArgumentError("A carta não é um TOML válido"))
    end
    site = merge(get(dict, "local", Dict()), get(dict, "lancamento", Dict()))
    field(k) = (s = strip(string(something(get(body, k, nothing), ""))); isempty(s) ? nothing : s)
    function number(k, fallback)
        field(k) === nothing && return fallback
        x = tryparse(Float64, replace(field(k), ',' => '.'))
        (x === nothing || !isfinite(x)) && throw(ArgumentError("O campo $k deve ser um número"))
        return x
    end
    # What was typed in the page wins; otherwise the card decides.
    latitude = number("latitude", get(site, "latitude", nothing))
    longitude = number("longitude", get(site, "longitude", nothing))
    place = get(site, "nome", nothing)
    notes = String[]
    if (latitude === nothing || longitude === nothing) && place !== nothing && field("wind") === nothing
        try
            latitude, longitude, place = locator(string(place))
        catch err
            err isa InterruptException && rethrow()
            push!(notes, err isa ArgumentError ? "$(err.msg)." : "Não consegui localizar '$place' (sem acesso ao Open-Meteo).")
        end
    end
    written = get(site, "data_hora", nothing)
    written === nothing && haskey(site, "data") && (written = strip("$(site["data"]) $(get(site, "hora", ""))"))
    when = parse_when(something(field("when"), written, ""))
    (latitude === nothing || longitude === nothing) &&
        push!(notes, "A carta não informa o local: use latitude e longitude, ou nome = \"cidade\".")
    when === nothing && push!(notes, "A carta não informa a data: use data_hora = \"15/01/2027 09:00\".")

    request = (; motor=get(body, "motor", nothing), latitude, longitude, when, wind=number("wind", nothing))
    data, gif = mktempdir() do dir
        haskey(dict, "estagio") ? analyze_orbital(dict, request, fetcher, dir) :
                                  analyze_sounding(dict, request, fetcher, dir)
    end
    append!(data["warnings"], notes)
    data["used"] = Dict("latitude" => latitude, "longitude" => longitude, "place" => place,
                        "when" => when === nothing ? nothing : Dates.format(when, "yyyy-mm-ddTHH:MM"))
    return data, gif
end

# --- Minimal HTTP server, bound to this computer only --------------------------
const LAST_GIF = Ref{Any}(nothing)

function respond(socket, status, type, body)
    write(socket, "HTTP/1.1 $status\r\nContent-Type: $type\r\nContent-Length: $(sizeof(body))\r\n",
          "Cache-Control: no-store\r\nX-Content-Type-Options: nosniff\r\nConnection: close\r\n\r\n")
    write(socket, body)
end
respond_json(socket, status, value) = respond(socket, status, "application/json; charset=utf-8", JSON.json(value))

function handle(socket, port, fetcher)
    request = split(readline(socket), ' ')
    headers = Dict{String,String}()
    while (line = readline(socket)) != ""
        parts = split(line, ':'; limit=2)
        length(parts) == 2 && (headers[lowercase(parts[1])] = strip(parts[2]))
    end
    length(request) >= 2 || return
    method, path = request[1], request[2]
    # Reject other host names (DNS rebinding) and requests forged by other web pages.
    get(headers, "host", "") in ("127.0.0.1:$port", "localhost:$port") ||
        return respond_json(socket, "403 Forbidden", Dict("error" => "Host não permitido"))
    if method == "GET" && path == "/"
        return respond(socket, "200 OK", "text/html; charset=utf-8", read(joinpath(@__DIR__, "index.html")))
    elseif method == "POST" && haskey(headers, "x-rocketsim")
        if path == "/api/gif"
            LAST_GIF[] === nothing && return respond_json(socket, "400 Bad Request", Dict("error" => "Analise uma carta primeiro"))
            return mktempdir() do dir
                respond(socket, "200 OK", "image/gif", read(LAST_GIF[](joinpath(dir, "voo.gif"))))
            end
        elseif path == "/api/analyze"
            n = something(tryparse(Int, get(headers, "content-length", "")), -1)
            0 < n <= MAX_BODY || return respond_json(socket, "413 Payload Too Large", Dict("error" => "Arquivo vazio ou grande demais"))
            data, gif = analyze(JSON.parse(String(read(socket, n))); fetcher)
            LAST_GIF[] = gif
            return respond_json(socket, "200 OK", data)
        end
    end
    respond_json(socket, "404 Not Found", Dict("error" => "Não encontrado"))
end

"""Serve the app on http://127.0.0.1:port until interrupted."""
function serve(; port=8050, fetcher=fetch_weather)
    server = listen(ip"127.0.0.1", port)
    println("RocketSim em http://127.0.0.1:$port  (Ctrl+C para sair)")
    while true
        socket = accept(server)
        try
            handle(socket, port, fetcher)
        catch err
            err isa InterruptException && rethrow()
            message = err isa ArgumentError ? err.msg : err isa ErrorException ? err.msg : "Erro na simulação. Veja o terminal."
            @warn "Falha na requisição" exception = (err, catch_backtrace())
            isopen(socket) && try respond_json(socket, "400 Bad Request", Dict("error" => message)) catch end
        finally
            close(socket)
        end
    end
end

end # module

abspath(PROGRAM_FILE) == @__FILE__() && RocketSimWeb.serve()
