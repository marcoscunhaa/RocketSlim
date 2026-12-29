using Test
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
    function motor_from(prop_g, total_g, points)
        mktempdir() do dir
            path = joinpath(dir, "teste.eng")
            open(path, "w") do io
                println(io, "TESTE 24 100 P $prop_g $total_g")
                foreach(p -> println(io, p[1], " ", p[2]), points)
            end
            load_eng(path)
        end
    end

    @testset "Simulador x solução fechada: empuxo e massa constantes" begin
        F, tb, m, g = 30.0, 2.0, 1.0, 9.80665
        motor = motor_from(1e-6, 1e-6, [(0.0, F), (tb, F)])
        result = simulate_vertical(motor, VerticalConfig(dry_mass_kg=m))
        a = F/m - g
        @test result.apogee_altitude_m ≈ a*tb^2/2 + (a*tb)^2/(2g) rtol=1e-6
        @test result.apogee_time_s ≈ tb + a*tb/g rtol=1e-6
    end

    @testset "Simulador x equação do foguete: massa variável" begin
        F, tb, g = 40.0, 2.0, 9.80665
        motor = motor_from(200, 200, [(0.0, F), (tb, F)])
        result = simulate_vertical(motor, VerticalConfig(dry_mass_kg=1.0))
        ve = F*tb/0.2
        v_burnout = ve*log(1.2/1.0) - g*tb
        @test result.solution(tb)[2] ≈ v_burnout rtol=1e-6
    end

    @testset "Decolagem só quando o empuxo supera o peso" begin
        g = 9.80665
        motor = motor_from(1e-6, 1e-6, [(0.0, 0.0), (1.0, 20.0), (2.0, 20.0)])
        result = simulate_vertical(motor, VerticalConfig(dry_mass_kg=1.0))
        @test result.liftoff_time_s ≈ g/20 atol=1e-6
        @test minimum(result.solution[1, :]) >= 0
        @test result.solution(result.liftoff_time_s / 2)[1] ≈ 0 atol=1e-12
        @test_throws ArgumentError simulate_vertical(motor, VerticalConfig(dry_mass_kg=5.0))
    end

    @testset "Pico durante a queima não vira apogeu no burnout" begin
        motor = motor_from(1e-6, 1e-6, [(0.0, 40.0), (0.5, 40.0), (0.6, 0.0), (6.0, 0.0)])
        result = simulate_vertical(motor, VerticalConfig(dry_mass_kg=1.0))
        @test 0.6 < result.apogee_time_s < 6.0
        @test result.solution(result.apogee_time_s)[2] ≈ 0.0 atol=1e-5
    end

    @testset ".eng sem o ponto (0, 0)" begin
        motor = motor_from(10, 20, [(0.1, 30.0), (1.0, 0.0)])
        @test motor.times_s[1] == 0.0
        @test thrust_at(motor, 0.05) ≈ 15.0
        @test motor.cumulative_impulse_Ns[end] ≈ 0.5*0.1*30 + 0.5*0.9*30
    end
end
