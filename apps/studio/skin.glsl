// Approximate shallow skin scattering with wavelength-dependent wrap lighting.
// Only row zero of makePalette is skin. Retain the engine BRDF and shadow mask.
vec3 surface = eveCoreShadeLight(N, V, albedo, metallic, roughness, L, radiance, 1.0);
if (vUV.y >= 1.0 / 6.0) return surface;
float nl = dot(N, L);
vec3 width = vec3(0.38, 0.18, 0.10);
vec3 wrapped = max(vec3(nl) + width, vec3(0.0)) / (1.0 + width);
vec3 spread = wrapped - max(nl, 0.0);
return surface + albedo * radiance * spread * 0.36;
