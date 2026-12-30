include(joinpath(@__DIR__, "..", "viz", "app.jl"))
using .RocketSimApp

_, screen = launch_app()
wait(screen)  # keeps Julia running until the window is closed
