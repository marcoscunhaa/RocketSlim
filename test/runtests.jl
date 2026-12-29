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
end
