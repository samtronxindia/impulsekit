#if canImport(Darwin)
import Darwin
#elseif canImport(Glibc)
import Glibc
#elseif canImport(WASILibc)
import WASILibc
#endif
#if canImport(Dispatch)
import Dispatch
#endif

@usableFromInline func _cos(_ a: Float) -> Float { cosf(a) }
@usableFromInline func _sin(_ a: Float) -> Float { sinf(a) }
@usableFromInline func _atan2(_ y: Float, _ x: Float) -> Float { atan2f(y, x) }

/// Milliseconds on a monotonic clock, for profiling.
func nowMs() -> Double {
    #if canImport(Dispatch)
    return Double(DispatchTime.now().uptimeNanoseconds) * 1e-6
    #else
    var t = timespec()
    clock_gettime(clockid_t(bitPattern: 1) , &t)
    return Double(t.tv_sec) * 1e3 + Double(t.tv_nsec) * 1e-6
    #endif
}

/// Splits `0..<count` into ranges and runs them on several cores (one core where Dispatch is missing).
///
/// Rule for callers: `body` may only write to slots owned by indices in its range, so that
/// results are identical whatever the number of threads.
@inline(__always)
func parallelFor(_ count: Int, grain: Int, enabled: Bool, _ body: (Range<Int>) -> Void) {
    #if canImport(Dispatch)
    if enabled && count >= 2 * grain {
        let chunks = min((count + grain - 1) / grain, 16)
        let size = (count + chunks - 1) / chunks
        // `body` goes to other threads, and stays alive until `concurrentPerform` returns.
        withoutActuallyEscaping(body) { body in
            let work = ParallelWork(run: body)
            DispatchQueue.concurrentPerform(iterations: chunks) { i in
                let lo = i * size, hi = min(count, lo + size)
                if lo < hi { work.run(lo..<hi) }
            }
        }
        return
    }
    #endif
    if count > 0 { body(0..<count) }
}

#if canImport(Dispatch)
/// The loop body of `parallelFor` on its way to other threads.
///
/// The compiler cannot see that this is safe, so it is said here: by the rule above, each chunk
/// writes only to the slots of its own range, and whatever else the chunks touch they only read.
private struct ParallelWork: @unchecked Sendable {
    let run: (Range<Int>) -> Void
}
#endif
