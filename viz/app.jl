module RocketSimApp

using GLMakie
using CairoMakie
using Printf
using RocketSim

export launch_app

const ROOT = normpath(joinpath(@__DIR__, ".."))

# Palette
const BG       = colorant"#0B1020"
const PANEL    = colorant"#131A2E"
const FIELD    = colorant"#1C2540"
const BORDER   = colorant"#2A355A"
const TEXT     = colorant"#E8ECF8"
const MUTED    = colorant"#8B96B8"
const ACCENT   = colorant"#4CC9F0"
const GREEN    = colorant"#52D69B"
const ORANGE   = colorant"#FFB454"
const RED      = colorant"#FF6B7A"
const GHOST    = colorant"#69739A"

const GRAVITY = ["Terra" => 9.80665, "Marte" => 3.721, "Lua" => 1.62]

"""Run one flight and sample it on a dense time grid. `air === nothing` means no atmosphere."""
function fly(motor::MotorCurve, cfg::VerticalConfig, air; diameter_m, drag_coefficient, samples::Int=600)
    r = air === nothing ? simulate_vertical(motor, cfg) :
        simulate_flight(motor, cfg; atmosphere=air, diameter_m, drag_coefficient)
    t_end = r.solution.t[end]
    t = sort!(unique!(vcat(collect(range(0, t_end; length=samples)),
                           filter(<=(t_end), motor.times_s), r.liftoff_time_s)))
    states = [r.solution(ti) for ti in t]
    n = air === nothing ? 0 : 3  # index offset: the 3D state is [x, y, h, vx, vy, vz]
    x = [air === nothing ? 0.0 : u[1] for u in states]
    y = [air === nothing ? 0.0 : u[2] for u in states]
    h = [u[air === nothing ? 1 : 3] for u in states]
    v = [u[air === nothing ? 2 : 6] for u in states]
    thrust = [thrust_at(motor, ti) for ti in t]
    mass = [r.dry_mass_kg + r.motor_casing_mass_kg + remaining_propellant(motor, ti) for ti in t]
    # Vertical acceleration, taken from the solved velocity so that drag is included.
    accel = [t[i] < r.liftoff_time_s ? 0.0 : r.solution(t[i], Val{1})[n == 0 ? 2 : 6] for i in eachindex(t)]
    return (; result=r, t, x, y, h, v, accel, thrust, mass)
end

function write_csv(path, f)
    open(path, "w") do io
        println(io, "tempo_s,leste_m,norte_m,altitude_m,velocidade_vertical_m_s,aceleracao_vertical_m_s2,empuxo_N,massa_kg")
        for i in eachindex(f.t)
            println(io, join((f.t[i], f.x[i], f.y[i], f.h[i], f.v[i], f.accel[i], f.thrust[i], f.mass[i]), ','))
        end
    end
    return path
end

function export_png(path, f, motor_name, source)
    fig = Figure(size=(1400, 900))
    Label(fig[0, 1:2], "RocketSim · $motor_name · $source", fontsize=20)
    for (pos, data, title, unit) in (((1, 1), f.h, "Altitude", "m"),
                                     ((1, 2), f.v, "Velocidade", "m/s"),
                                     ((2, 1), f.accel, "Aceleração", "m/s²"),
                                     ((2, 2), f.thrust, "Empuxo", "N"))
        ax = CairoMakie.Axis(fig[pos...]; title, xlabel="Tempo (s)", ylabel=unit)
        CairoMakie.lines!(ax, f.t, data; linewidth=3)
    end
    save(path, fig; backend=CairoMakie)
    return path
end

motor_files(dir) = sort!(filter(n -> endswith(lowercase(n), ".eng"), readdir(dir)))

"""
    build_app(; motors_dir, output_dir)

Build the interactive window layout and return the figure with its controls.
"""
function build_app(; motors_dir=joinpath(ROOT, "data", "motors"),
                     output_dir=joinpath(ROOT, "results"), fetcher=fetch_openmeteo)
    files = motor_files(motors_dir)
    isempty(files) && error("Nenhum arquivo .eng em $motors_dir")
    defaults = load_vertical_config(joinpath(ROOT, "examples", "rocket.toml"))

    fig = Figure(size=(1440, 940), backgroundcolor=BG, figure_padding=18)
    side = fig[1, 1] = GridLayout(valign=:top, tellheight=false)
    main = fig[1, 2] = GridLayout()
    colsize!(fig.layout, 1, Fixed(320))
    colgap!(fig.layout, 20)

    heading(pos, txt) = Label(pos, txt; color=MUTED, fontsize=12, font=:bold, halign=:left, tellwidth=false)

    # --- Controls ---------------------------------------------------------
    Label(side[1, 1], "RocketSim"; color=TEXT, fontsize=30, font=:bold, halign=:left, tellwidth=false)
    Label(side[2, 1], "Simulador de voo vertical"; color=MUTED, fontsize=14, halign=:left, tellwidth=false)

    heading(side[3, 1], "MOTOR")
    menu = Menu(side[4, 1]; options=files, default=first(files), width=320, textcolor=TEXT,
                selection_cell_color_inactive=FIELD, cell_color_inactive_even=FIELD,
                cell_color_inactive_odd=FIELD, cell_color_hover=BORDER,
                cell_color_active=BORDER, dropdown_arrow_color=ACCENT)

    heading(side[5, 1], "LOCAL (só muda a gravidade)")
    places = side[6, 1] = GridLayout()
    place = Observable(1)
    place_buttons = map(enumerate(GRAVITY)) do (i, (name, _))
        Button(places[1, i]; label=name, width=100, height=34, cornerradius=8,
               buttoncolor=@lift($place == i ? ACCENT : FIELD),
               labelcolor=@lift($place == i ? BG : TEXT),
               buttoncolor_hover=BORDER, labelcolor_hover=TEXT)
    end
    colgap!(places, 10)

    function slider(row, title, range, start, fmt)
        box = side[row, 1] = GridLayout()
        heading(box[1, 1], title)
        value = Label(box[1, 2], ""; color=ACCENT, font=:bold, halign=:right)
        s = Slider(box[2, 1:2]; range, startvalue=start, color_active=ACCENT,
                   color_active_dimmed=ACCENT, color_inactive=FIELD)
        on(v -> value.text[] = fmt(v), s.value; update=true)
        rowgap!(box, 6)
        return s
    end
    mass = slider(7, "MASSA SECA (sem o motor)", 0.05:0.05:10.0, defaults.dry_mass_kg,
                  v -> @sprintf("%.2f kg", v))
    alt0 = slider(8, "ALTITUDE INICIAL", 0:10:3000, defaults.initial_altitude_m,
                  v -> @sprintf("%.0f m", v))
    vel0 = slider(9, "VELOCIDADE INICIAL", 0:1:100, defaults.initial_velocity_m_s,
                  v -> @sprintf("%.0f m/s", v))

    button(pos, label; width=155) = Button(pos; label, width, height=30, cornerradius=8,
        fontsize=13, buttoncolor=FIELD, labelcolor=TEXT,
        buttoncolor_hover=BORDER, labelcolor_hover=TEXT)

    heading(side[10, 1], "AR E TEMPO (só na Terra)")
    modes = side[11, 1] = GridLayout()
    mode = Observable(2)
    mode_buttons = map(enumerate(("Sem ar", "Padrão", "Open-Meteo"))) do (i, name)
        Button(modes[1, i]; label=name, width=100, height=30, cornerradius=8, fontsize=13,
               buttoncolor=@lift($mode == i ? ACCENT : FIELD),
               labelcolor=@lift($mode == i ? BG : TEXT),
               buttoncolor_hover=BORDER, labelcolor_hover=TEXT)
    end
    colgap!(modes, 10)
    cd = slider(12, "COEFICIENTE DE ARRASTO (Cd)", 0.0:0.05:1.5, 0.5, v -> @sprintf("%.2f", v))
    diameter = slider(13, "DIÂMETRO DO FOGUETE", 20:1:200, 66, v -> @sprintf("%d mm", v))

    coords = side[14, 1] = GridLayout()
    heading(coords[1, 1], "LATITUDE")
    heading(coords[1, 2], "LONGITUDE")
    textbox(pos, value) = Textbox(pos; stored_string=value, width=155, height=30, fontsize=13,
        textcolor=TEXT, boxcolor=FIELD, boxcolor_focused=BORDER, boxcolor_hover=BORDER,
        bordercolor=BORDER, cursorcolor=ACCENT)
    lat = textbox(coords[2, 1], "-3.73")
    lon = textbox(coords[2, 2], "-38.52")
    rowgap!(coords, 4)
    colgap!(coords, 10)
    hours = slider(15, "PREVISÃO PARA DAQUI A", 0:1:72, 0, v -> "$v h")
    fetch_button = button(side[16, 1], "Buscar tempo (Enter em lat/lon)"; width=320)

    heading(side[17, 1], "COMPARAR  ·  EXPORTAR")
    tools = side[18, 1] = GridLayout()
    pin_button = button(tools[1, 1], "Fixar referência")
    clear_button = button(tools[1, 2], "Limpar")
    png_button = button(tools[2, 1], "Salvar PNG")
    csv_button = button(tools[2, 2], "Salvar CSV")
    rowgap!(tools, 8)
    colgap!(tools, 10)
    reset_button = button(side[19, 1], "Restaurar padrão"; width=320)
    rowgap!(side, 7)

    # --- Status and result cards ------------------------------------------
    status_text = Observable("")
    status_color = Observable(MUTED)
    Label(main[1, 1:5], status_text; color=status_color, fontsize=14, halign=:left,
          tellwidth=false, height=20)

    function card(col, title)
        Box(main[2, col]; color=PANEL, strokecolor=BORDER, cornerradius=12)
        box = main[2, col] = GridLayout(alignmode=Outside(14))
        Label(box[1, 1], title; color=MUTED, fontsize=12, font=:bold, tellwidth=false)
        value = Observable("—")
        Label(box[2, 1], value; color=TEXT, fontsize=27, font=:bold, tellwidth=false)
        note = Observable(" ")
        Label(box[3, 1], note; color=MUTED, fontsize=12, tellwidth=false)
        rowgap!(box, 4)
        return (; value, note)
    end
    apogee = card(1, "APOGEU")
    peaktime = card(2, "TEMPO ATÉ O APOGEU")
    speed = card(3, "VELOCIDADE MÁXIMA")
    ratio = card(4, "EMPUXO / PESO (MÁX.)")
    drift = card(5, "DERIVA NO APOGEU")
    rowsize!(main, 2, Fixed(110))

    # --- Plots ------------------------------------------------------------
    flight = Observable{Any}(nothing)
    reference = Observable{Any}(nothing)
    motor_name = Ref("")

    function plot(pos, title, unit, field, color)
        ax = GLMakie.Axis(pos; title, ylabel=unit, xlabel="Tempo (s)", titlealign=:left,
                  backgroundcolor=PANEL, titlecolor=TEXT, xlabelcolor=MUTED, ylabelcolor=MUTED,
                  xticklabelcolor=MUTED, yticklabelcolor=MUTED,
                  xgridcolor=BORDER, ygridcolor=BORDER, topspinevisible=false,
                  rightspinevisible=false, leftspinecolor=BORDER, bottomspinecolor=BORDER,
                  xtickcolor=BORDER, ytickcolor=BORDER)
        points(f) = Point2f.(f.t, getfield(f, field))
        # A plot with no points at all has no axis limits and crashes, so keep a placeholder.
        lines!(ax, lift(f -> f === nothing ? Point2f[] : points(f), reference);
               color=GHOST, linewidth=2, linestyle=:dash)
        lines!(ax, lift(f -> f === nothing ? [Point2f(0, 0)] : points(f), flight); color, linewidth=3)
        vlines!(ax, lift(f -> [f === nothing ? 0.0 : f.result.burn_time_s], flight);
                color=(ORANGE, 0.6), linestyle=:dot)
        return ax
    end
    plots = main[3:4, 1:5] = GridLayout()
    axes = [plot(plots[1, 1], "Altitude", "m", :h, ACCENT),
            plot(plots[1, 2], "Velocidade vertical", "m/s", :v, GREEN),
            plot(plots[2, 1], "Aceleração vertical", "m/s²", :accel, RED),
            plot(plots[2, 2], "Empuxo", "N", :thrust, ORANGE)]
    Label(main[5, 1:5], "Pontilhada: fim da queima · Tracejada: referência · Modelo de ponto de massa, Cd constante, sem paraquedas · Dados do tempo: Open-Meteo.com (CC BY 4.0)";
          color=MUTED, fontsize=12, halign=:left, tellwidth=false)
    rowgap!(main, 12)
    colgap!(main, 14)

    # --- Behaviour --------------------------------------------------------
    say(msg, color=MUTED) = (status_color[] = color; status_text[] = msg)
    cards = (apogee, peaktime, speed, ratio, drift)
    weather = Ref{Any}(nothing)
    source = Ref("")

    function update!()
        try
            name = menu.selection[]
            motor = load_eng(joinpath(motors_dir, name))
            g = last(GRAVITY[place[]])
            cfg = VerticalConfig(dry_mass_kg=mass.value[], initial_altitude_m=alt0.value[],
                                 initial_velocity_m_s=vel0.value[], gravity_m_s2=g,
                                 max_time_s=3600.0)
            air, source[] = if place[] != 1 || mode[] == 1
                nothing, "sem ar"
            elseif mode[] == 2
                standard_atmosphere(), "atmosfera padrão"
            elseif weather[] === nothing
                throw(ArgumentError("Clique em “Buscar tempo” para carregar o Open-Meteo"))
            else
                weather[], weather[].label
            end
            f = fly(motor, cfg, air; diameter_m=diameter.value[] / 1000, drag_coefficient=cd.value[])
            r = f.result
            motor_name[] = motor.designation
            flight[] = f
            ref = reference[]
            apogee.value[] = @sprintf("%.1f m", r.apogee_altitude_m)
            apogee.note[] = ref === nothing ? " " :
                @sprintf("%+.1f m vs. referência", r.apogee_altitude_m - ref.result.apogee_altitude_m)
            peaktime.value[] = @sprintf("%.2f s", r.apogee_time_s)
            peaktime.note[] = @sprintf("queima de %.2f s", r.burn_time_s)
            speed.value[] = @sprintf("%.1f m/s", maximum(f.v))
            speed.note[] = @sprintf("%.0f km/h", 3.6 * maximum(f.v))
            ratio.value[] = @sprintf("%.1f", maximum(f.thrust ./ (f.mass .* g)))
            ratio.note[] = @sprintf("massa na rampa: %.3f kg", r.initial_mass_kg)
            drift.value[] = @sprintf("%.1f m", hypot(f.x[end], f.y[end]))
            drift.note[] = air === nothing ? "sem vento" :
                @sprintf("vento no solo: %.1f m/s", hypot(air.wind_east_m_s[1], air.wind_north_m_s[1]))
            say("Motor $(motor.designation) · $(source[])")
        catch err
            flight[] = nothing
            foreach(c -> (c.value[] = "—"; c.note[] = " "), cards)
            say(err isa ArgumentError ? "⚠ $(err.msg)." :
                "⚠ Erro: $(sprint(showerror, err))", RED)
        end
        foreach(autolimits!, axes)
        return nothing
    end

    function save_as(ext, writer)
        f = flight[]
        f === nothing && return say("⚠ Não há voo válido para salvar.", RED)
        try
            mkpath(output_dir)
            stem = replace(motor_name[], r"[^A-Za-z0-9_-]" => "_")
            path = joinpath(output_dir, "voo_$(stem)_$(round(Int, 100 * mass.value[]))cg.$ext")
            writer(path, f)
            say("Salvo em $path", GREEN)
        catch err
            say("⚠ Não foi possível salvar: $(sprint(showerror, err))", RED)
        end
    end

    function load_weather!()
        number(box) = tryparse(Float64, replace(strip(box.stored_string[]), ',' => '.'))
        latitude, longitude = number(lat), number(lon)
        (latitude === nothing || longitude === nothing) &&
            return say("⚠ Latitude e longitude devem ser números.", RED)
        say("Buscando a previsão no Open-Meteo…")
        try
            weather[] = fetcher(latitude, longitude; hours_ahead=hours.value[])
            mode[] = 3
            place[] = 1
            update!()
        catch err
            say(err isa ArgumentError ? "⚠ $(err.msg)." :
                "⚠ Não foi possível buscar o tempo. Confira a internet e tente de novo.", RED)
            @warn "Falha ao consultar o Open-Meteo" exception = err
        end
    end
    on(_ -> load_weather!(), fetch_button.clicks)
    on(_ -> load_weather!(), lat.stored_string)
    on(_ -> load_weather!(), lon.stored_string)
    for (i, b) in enumerate(mode_buttons)
        on(b.clicks) do _
            mode[] = i
            update!()
        end
    end

    on(_ -> update!(), menu.selection)
    for s in (mass, alt0, vel0, cd, diameter)
        on(_ -> update!(), s.value)
    end
    for (i, b) in enumerate(place_buttons)
        on(b.clicks) do _
            place[] = i
            update!()
        end
    end
    on(pin_button.clicks) do _
        flight[] === nothing && return say("⚠ Não há voo válido para fixar.", RED)
        reference[] = flight[]
        update!()
        say("Referência fixada. Mude os valores para comparar.", GREEN)
    end
    on(clear_button.clicks) do _
        reference[] = nothing
        update!()
    end
    on(png_button.clicks) do _
        save_as("png", (path, f) -> export_png(path, f, motor_name[], source[]))
    end
    on(csv_button.clicks) do _
        save_as("csv", write_csv)
    end
    on(reset_button.clicks) do _
        set_close_to!(mass, defaults.dry_mass_kg)
        set_close_to!(alt0, defaults.initial_altitude_m)
        set_close_to!(vel0, defaults.initial_velocity_m_s)
        place[] = 1
        mode[] = 2
        set_close_to!(cd, 0.5)
        set_close_to!(diameter, 66)
        reference[] = nothing
        update!()
    end

    update!()
    controls = (; menu, mass, alt0, vel0, place_buttons, mode_buttons, cd, diameter, lat, lon,
                hours, fetch_button, pin_button, clear_button, png_button, csv_button, reset_button)
    return (; fig, controls, flight, reference, status_text, cards)
end

"""Open the interactive RocketSim window."""
function launch_app(; kwargs...)
    GLMakie.activate!(title="RocketSim", focus_on_show=true)
    app = build_app(; kwargs...)
    screen = display(app.fig)
    return app, screen
end

end # module
