using Test
using Dates
include(joinpath(@__DIR__, "..", "web", "server.jl"))
using RocketSim
using DifferentialEquations

const ROOT = normpath(joinpath(@__DIR__, ".."))

@testset "RocketSim — Stage 1" begin
    @testset "Solução analítica: queda livre" begin
        y0, v0, g, t = 120.0, 0.0, 9.80665, 2.5
        prob = RocketSim.vacuum_problem(y0, v0, g, t)
        sol = solve(prob, Tsit5(); reltol=1e-11, abstol=1e-11)
        ya, va = vacuum_solution(t, y0, v0, g)
        @test sol[1, end] ≈ ya atol=1e-7
        @test sol[2, end] ≈ va atol=1e-9
    end

    @testset "Solução analítica: lançamento vertical sem arrasto" begin
        y0, v0, g, t = 0.0, 80.0, 9.80665, 3.0
        prob = RocketSim.vacuum_problem(y0, v0, g, t)
        sol = solve(prob, Tsit5(); reltol=1e-11, abstol=1e-11)
        ya, va = vacuum_solution(t, y0, v0, g)
        @test sol[1, end] ≈ ya atol=1e-7
        @test sol[2, end] ≈ va atol=1e-9
        @test vacuum_solution(v0/g, y0, v0, g)[1] ≈ v0^2/(2g) atol=1e-10
    end

    @testset "Configuração TOML" begin
        cfg = load_vertical_config(joinpath(ROOT, "examples", "rocket.toml"))
        @test cfg.dry_mass_kg == 1.20
        @test cfg.gravity_m_s2 ≈ 9.80665
    end

    @testset "Parser .eng e balanço de massa" begin
        motor = load_eng(joinpath(ROOT, "data", "motors", "EXEMPLO_FICTICIO.eng"))
        @test motor.burn_time_s == 1.0
        @test thrust_at(motor, -1.0) == 0.0
        @test thrust_at(motor, 0.2) ≈ 60.0
        @test remaining_propellant(motor, 0.0) ≈ motor.propellant_mass_kg
        @test remaining_propellant(motor, motor.burn_time_s) == 0.0
        @test 0 <= remaining_propellant(motor, 0.5) <= motor.propellant_mass_kg
    end

    @testset "Voo vertical termina no apogeu" begin
        motor = load_eng(joinpath(ROOT, "data", "motors", "EXEMPLO_FICTICIO.eng"))
        cfg = VerticalConfig(dry_mass_kg=1.2, max_time_s=120.0)
        result = simulate_vertical(motor, cfg)
        @test result.apogee_altitude_m > 0
        @test result.apogee_time_s > motor.burn_time_s
        @test result.solution[2, end] ≈ 0.0 atol=1e-5
        @test result.initial_mass_kg > result.burnout_mass_kg
    end

    # Writes a temporary .eng so that the real parser is exercised too.
    function motor_from(prop_kg, total_kg, points)
        mktempdir() do dir
            path = joinpath(dir, "teste.eng")
            open(path, "w") do io
                println(io, "TESTE 24 100 P $prop_kg $total_kg")
                foreach(p -> println(io, p[1], " ", p[2]), points)
            end
            load_eng(path)
        end
    end

    @testset "Simulador x solução fechada: empuxo e massa constantes" begin
        F, tb, m, g = 30.0, 2.0, 1.0, 9.80665
        motor = motor_from(1e-9, 1e-9, [(0.0, F), (tb, F)])
        result = simulate_vertical(motor, VerticalConfig(dry_mass_kg=m))
        a = F/m - g
        @test result.apogee_altitude_m ≈ a*tb^2/2 + (a*tb)^2/(2g) rtol=1e-6
        @test result.apogee_time_s ≈ tb + a*tb/g rtol=1e-6
    end

    @testset "Simulador x equação do foguete: massa variável" begin
        F, tb, g = 40.0, 2.0, 9.80665
        motor = motor_from(0.2, 0.2, [(0.0, F), (tb, F)])
        result = simulate_vertical(motor, VerticalConfig(dry_mass_kg=1.0))
        ve = F*tb/0.2
        v_burnout = ve*log(1.2/1.0) - g*tb
        @test result.solution(tb)[2] ≈ v_burnout rtol=1e-6
    end

    @testset "Decolagem só quando o empuxo supera o peso" begin
        g = 9.80665
        motor = motor_from(1e-9, 1e-9, [(0.0, 0.0), (1.0, 20.0), (2.0, 20.0)])
        result = simulate_vertical(motor, VerticalConfig(dry_mass_kg=1.0))
        @test result.liftoff_time_s ≈ g/20 atol=1e-6
        @test minimum(result.solution[1, :]) >= 0
        @test result.solution(result.liftoff_time_s / 2)[1] ≈ 0 atol=1e-12
        @test_throws ArgumentError simulate_vertical(motor, VerticalConfig(dry_mass_kg=5.0))
    end

    @testset "Pico durante a queima não vira apogeu no burnout" begin
        motor = motor_from(1e-9, 1e-9, [(0.0, 40.0), (0.5, 40.0), (0.6, 0.0), (6.0, 0.0)])
        result = simulate_vertical(motor, VerticalConfig(dry_mass_kg=1.0))
        @test 0.6 < result.apogee_time_s < 6.0
        @test result.solution(result.apogee_time_s)[2] ≈ 0.0 atol=1e-5
    end

    @testset ".eng sem o ponto (0, 0)" begin
        motor = motor_from(0.01, 0.02, [(0.1, 30.0), (1.0, 0.0)])
        @test motor.times_s[1] == 0.0
        @test thrust_at(motor, 0.05) ≈ 15.0
        @test motor.cumulative_impulse_Ns[end] ≈ 0.5*0.1*30 + 0.5*0.9*30
    end

    @testset "Atmosfera padrão" begin
        air = air_at(standard_atmosphere(), 0.0)
        @test air.density_kg_m3 ≈ 1.225 atol=1e-3
        @test air_at(standard_atmosphere(), 5000.0).pressure_Pa ≈ 54_020 rtol=1e-3
    end

    @testset "Open-Meteo: leitura da resposta" begin
        hourly = Dict{String,Any}("time" => ["2026-12-30T12:00"], "temperature_2m" => [30.0],
            "surface_pressure" => [1008.0], "wind_speed_10m" => [5.0], "wind_direction_10m" => [90.0])
        for (level, z) in ((1000, 5.0), (925, 800.0), (850, 1500.0))
            hourly["geopotential_height_$(level)hPa"] = [z]
            hourly["temperature_$(level)hPa"] = [20.0]
            hourly["wind_speed_$(level)hPa"] = [10.0]
            hourly["wind_direction_$(level)hPa"] = [180.0]
        end
        atm = parse_openmeteo(RocketSim.JSON.json(Dict("elevation" => 20.0, "hourly" => hourly)))
        @test atm.altitude_m == [30.0, 800.0, 1500.0]  # underground level skipped
        @test atm.wind_east_m_s[1] ≈ -5.0              # from the east, blows west
        @test atm.wind_north_m_s[2] ≈ 10.0             # from the south, blows north
        @test atm.pressure_Pa[1] == 100_800.0
        @test_throws ArgumentError parse_openmeteo("{\"reason\": \"erro\"}")
        @test_throws ArgumentError RocketSim.openmeteo_url(91, 0)
    end

    @testset "Voo com arrasto e vento" begin
        motor = load_eng(joinpath(ROOT, "data", "motors", "EXEMPLO_FICTICIO.eng"))
        cfg = VerticalConfig(dry_mass_kg=0.6, max_time_s=120.0)
        vacuum = simulate_vertical(motor, cfg)
        calm = simulate_flight(motor, cfg; drag_coefficient=0.0)
        @test calm.apogee_altitude_m ≈ vacuum.apogee_altitude_m rtol=1e-5
        @test calm.drift_m == 0
        dragged = simulate_flight(motor, cfg)
        @test dragged.apogee_altitude_m < vacuum.apogee_altitude_m
        base = standard_atmosphere()
        windy = Atmosphere(base.altitude_m, base.temperature_K, base.pressure_Pa,
                           fill(5.0, length(base.altitude_m)), base.wind_north_m_s, 0.0, "vento de oeste")
        flight = simulate_flight(motor, cfg; atmosphere=windy)
        @test flight.drift_m > 1
        @test flight.solution(motor.burn_time_s)[1] < 0  # weathercocks into the wind
        @test flight.solution(motor.burn_time_s)[2] == 0
    end

    @testset "Ficha de lançamento e análise de voo" begin
        card = load_card(joinpath(ROOT, "data", "cards", "exemplo.toml"))
        st = stability(card)
        @test card.cg_m < st.cp_m < card.nose_length_m + card.body_length_m
        air = air_at(standard_atmosphere(), 0.0)
        @test 0.2 < drag_coefficient_at(card, 100.0, air) < 1.0
        @test flutter_speed(card, air) > 0
        @test RocketSim.recovery_temperature(288.15, 0.0) == 288.15

        m = fly_mission(card)
        tel = m.telemetry
        @test issorted(tel.time_s)
        @test tel.altitude_m[end] ≈ 0 atol=1e-6
        @test maximum(tel.altitude_m) ≈ m.summary.apogee_m rtol=1e-3
        @test tel.propellant_kg[1] ≈ 0.9
        @test tel.propellant_kg[end] ≈ 0 atol=1e-9
        @test m.summary.specific_impulse_s ≈ 170 atol=1
        # Terminal velocity under the parachute: weight equals drag at the ground.
        v = sqrt(2 * tel.mass_kg[end] * 9.80665 / (air.density_kg_m3 * card.chute_cd * π * card.chute_diameter_m^2 / 4))
        @test m.summary.landing_speed_m_s ≈ v rtol=0.01
        @test occursin("Verificações", mission_report(m))

        fake(lat, lon; hours_ahead=0) = lat > 0 ? error("sem rede") : standard_atmosphere()
        ranked, failed = rank_sites(card; fetcher=fake)
        @test length(ranked) == 2 && length(failed) == 4
    end

    @testset "Orbital: Falcon 1 voo 4" begin
        @test ussa(0.0).rho ≈ 1.225 atol=1e-3
        @test ussa(100e3).rho ≈ 5.604e-7 rtol=1e-6
        r = RocketSim.R_EARTH + 400e3
        circular = orbit_apsides(0.0, r, sqrt(RocketSim.MU_EARTH / r), 0.0)
        @test circular.perigee_m ≈ 400e3 atol=50
        @test circular.apogee_m ≈ 400e3 atol=50
        m = fly_orbital(load_vehicle(joinpath(ROOT, "data", "veiculos", "falcon1_voo4.toml")))
        @test m.liftoff_mass_kg ≈ 27743
        @test m.reached
        @test m.orbit.perigee_m ≈ 330e3 rtol=0.05
        @test m.orbit.apogee_m ≈ 650e3 rtol=0.05
        @test m.reserve_kg > 0
        @test issorted(m.telemetry.time_s)
    end

    @testset "Clima por data e aplicativo web" begin
        today = RocketSim.Date(2026, 12, 30)
        url(y, m, d) = RocketSim.weather_url(-5.9, -35.2, DateTime(y, m, d, 9); today)
        @test url(2026, 12, 31)[2] == :previsao
        @test url(2024, 3, 1)[2] == :arquivo
        @test url(2008, 9, 29)[2] == :era5
        @test !occursin("forecast_hours", url(2026, 12, 31)[1])
        @test_throws ArgumentError url(2027, 6, 1)

        offline(args...) = error("sem rede")
        data, _ = RocketSimWeb.analyze(Dict{String,Any}("example" => "sondagem", "latitude" => "-5.9",
            "longitude" => "-35.2", "when" => "2026-12-31T09:00"); fetcher=offline)
        @test data["kind"] == "sondagem"
        @test any(contains("indisponível"), data["warnings"])
        @test !isempty(RocketSim.JSON.json(data))
        @test_throws ArgumentError RocketSimWeb.analyze(Dict{String,Any}())
        @test_throws ArgumentError RocketSimWeb.analyze(Dict{String,Any}("card" => "[["))
        card = replace(read(joinpath(ROOT, "data", "cards", "exemplo.toml"), String),
                       "EXEMPLO_FICTICIO_K.eng" => "../../Project.toml")
        @test_throws ArgumentError RocketSimWeb.analyze(Dict{String,Any}("card" => card))
    end

    @testset "Local e data lidos da carta" begin
        today = Date(2026, 12, 30)
        when(x) = RocketSimWeb.parse_when(x; today)
        @test when("15/01/2027 09:30") == DateTime(2027, 1, 15, 9, 30)
        @test when("2027-01-15T14:00") == DateTime(2027, 1, 15, 14)
        @test when("amanhã 8h") == DateTime(2026, 12, 31, 8)
        @test when("15/01/2027") == DateTime(2027, 1, 15, 9)
        @test_throws ArgumentError when("31/02/2027")
        @test_throws ArgumentError when("semana que vem")
        @test RocketSimWeb.locate("alcantara")[3] == "Alcântara (MA)"

        asked = []
        calm(args...) = (push!(asked, args); (atmosphere=standard_atmosphere(), kind=:previsao))
        data, _ = RocketSimWeb.analyze(Dict{String,Any}("example" => "sondagem"); fetcher=calm)
        @test asked[1][1:2] == (-5.92, -35.16)
        @test data["used"]["place"] == "Barreira do Inferno (RN)"
        @test data["used"]["when"] !== nothing
    end
end
