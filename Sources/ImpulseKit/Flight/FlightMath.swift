#if canImport(Darwin)
import Darwin
#elseif canImport(Glibc)
import Glibc
#elseif canImport(WASILibc)
import WASILibc
#endif

// The C library's math for the flight files, under one spelling on every platform.
@usableFromInline func _exp(_ x: Float) -> Float { expf(x) }
@usableFromInline func _log(_ x: Float) -> Float { logf(x) }
@usableFromInline func _pow(_ x: Float, _ y: Float) -> Float { powf(x, y) }
@usableFromInline func _tan(_ x: Float) -> Float { tanf(x) }
@usableFromInline func _tanh(_ x: Float) -> Float { tanhf(x) }
@usableFromInline func _acos(_ x: Float) -> Float { acosf(max(-1, min(1, x))) }
@usableFromInline func _asin(_ x: Float) -> Float { asinf(max(-1, min(1, x))) }
