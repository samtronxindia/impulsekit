import SwiftUI
import ImpulseKit

/// The world on screen: a frame clock, a canvas, a finger and three controls.
struct PlaygroundView: View {
    @State private var simulation = Simulation()
    @State private var isPaused = false
    @State private var stepsPerSecond = 60

    var body: some View {
        VStack(spacing: 0) {
            GeometryReader { proxy in
                let camera = Camera(viewSize: proxy.size)
                // The timeline calls back once per displayed frame.
                TimelineView(.animation) { timeline in
                    let world = simulation.world
                    Canvas { context, _ in
                        WorldRenderer.draw(world, in: &context, camera: camera)
                    }
                    // The frame clock drives the fixed steps. See `Simulation.advance`.
                    .onChange(of: timeline.date) {
                        simulation.advance(to: timeline.date)
                    }
                    .overlay(alignment: .topLeading) {
                        Text(simulation.status)
                            .font(.caption.monospacedDigit())
                            .foregroundStyle(.secondary)
                            .padding(8)
                    }
                }
                .contentShape(Rectangle())
                .gesture(
                    DragGesture(minimumDistance: 0)
                        .onChanged { simulation.touch(at: camera.world($0.location)) }
                        .onEnded { _ in simulation.endTouch() }
                )
            }
            controls
        }
    }

    private var controls: some View {
        HStack(spacing: 12) {
            // `fixedSize` keeps each label on one line. The picker gives up width instead.
            Button(isPaused ? "Play" : "Pause", systemImage: isPaused ? "play.fill" : "pause.fill") {
                isPaused.toggle()
                simulation.isPaused = isPaused
            }
            .fixedSize()
            Button("Reset", systemImage: "arrow.counterclockwise") {
                simulation.reset()
            }
            .fixedSize()
            Spacer(minLength: 0)
            // 120 steps per second is twice the work of 60. On a 120 Hz screen it is also twice as smooth.
            Picker("Steps per second", selection: $stepsPerSecond) {
                Text("60 Hz").tag(60)
                Text("120 Hz").tag(120)
            }
            .pickerStyle(.segmented)
            .frame(maxWidth: 150)
        }
        .padding(.horizontal)
        .padding(.vertical, 10)
        .onChange(of: stepsPerSecond) {
            simulation.stepsPerSecond = stepsPerSecond
        }
    }
}

#Preview {
    PlaygroundView()
}
