// fsim: the sea, drawn over the ground wherever the ground is the sea's floor (world::Clouds, after the clouds' shade
// on the ground and before the vehicles). One pass over the frame: each pixel's ray meets the WGS84 ellipsoid (mean sea
// level, as the terrain has it), and the sea there is lit as Bruneton, Neyret & Holzschuch light it ("Real-time
// Realistic Ocean Lighting using Seamless Transitions from Geometry to BRDF", Eurographics 2010; Proland, INRIA, BSD-3,
// see LICENSE-Proland.txt):
//
// - The waves are GodotOceanWaves' FFT ocean (ocean/spectrum.comp ...): three cascades, each a band of the spectrum,
//   their slopes and squared slopes read at the level the pixel's footprint asks for (LEAN mapping). What a pixel holds
//   is a mean slope (its normal) and the variance round it (its roughness), so a sea seen from far off is as rough as
//   it is near, only finer than a pixel: the sun's glitter becomes the broad glint it is from the air, with no aliasing
//   and no tiling. What is finer than the smallest cascade (capillaries) comes from Cox & Munk's measured slope variance
//   for the wind.
// - The light: the sky reflected (Bruneton's atmosphere, the same tables the clouds are lit by) with the Fresnel
//   averaged over the slopes; the sun reflected by the waves' slope distribution (an anisotropic Beckmann BRDF with
//   Smith's masking), dimmed by the clouds' shadow; light scattered up out of deep water; the foam where crests break.
// - The sea's floor: GEBCO 2026's water depth (tools/data/ocean_map) - the imagery, which shows shallow water's colours as
//   they are, is seen through the sea as far as the depth lets light down and back (Jerlov's clear ocean water, its
//   reflectance and attenuation), so reefs and banks keep their colours while the deep ocean is the sea's own.
// - Seen as the land beside it is: lit by the terrain's light (world::setDaylight) as a surface of its apparent
//   reflectance, and hazed by the terrain's aerial perspective (world/Scattering.cpp).
// - The shore: the terrain's sea floor is drawn below sea level (world::setSeaFloorDepth) and the sea is depth-tested
//   between the two, so the land at the shore hides it however low it lies.
//
// Blended as out = S + frame * A: S the sea's own light, A how much of the imagery under it is still seen. Drawn on
// ocean.vert's grid: near the eye its waves stand up (the grid's points, interpolated, are where the sea is); farther
// off each pixel meets the ellipsoid itself, the waves flat by then and the grid's triangles kilometres wide.

#version 450

#define fsimClampMax P_screen.zw
#define SHADOW_CASCADE_COUNT 3

#include "clouds/types.glsl"
#include "fsim/params.glsl"
#include "fsim/prelude.glsl"
#include "fsim/atmosphere.glsl"
#include "core/math.glsl"
#include "core/interleavedGradientNoise.glsl"
#include "core/raySphereIntersection.glsl"
#define OCEAN_SHORE_MAP
#include "ocean/ocean.glsl"

layout(set = 0, binding = 9) uniform sampler2DArray shadowBuffer; // the clouds' shadow map, this frame's
layout(set = 0, binding = 21) uniform sampler2DArray slopeMap;     // each cascade's sx, sz, sx^2, sz^2, mipmapped
layout(set = 0, binding = 22) uniform sampler2DArray foamMap;      // each cascade's foam, mipmapped
layout(set = 0, binding = 23) uniform sampler2D seaMap;            // GEBCO: the depth (log-coded), the water's share
layout(set = 0, binding = 31) uniform sampler2D cloudsResolved;    // the clouds this frame (full size, premultiplied)
layout(location = 0) in vec3 vSurface;  // ocean.vert's: the undisplaced point (from the eye, m)
layout(location = 1) in vec3 vPosition; // and where the waves have moved it
layout(location = 2) in float vMiss;    // over 0 in a triangle reaching past the horizon
layout(location = 3) in vec3 vSunIrrad; // Bruneton sun illuminance hoisted to vertex stage
layout(location = 4) in vec3 vSkyIrrad; // Bruneton sky irradiance hoisted to vertex stage
layout(location = 0) out vec4 outColor;

#include "fsim/cloudShadow.glsl"

// Value noise (a hash per lattice point, smoothly interpolated) and three octaves of it: the sea's large-scale
// patches of rougher and smoother water
float hash12(vec2 p) {
  vec3 q = fract(vec3(p.xyx) * 0.1031);
  q += dot(q, q.yzx + 33.33);
  return fract((q.x + q.y) * q.z);
}
float valueNoise(vec2 x) {
  vec2 i = floor(x), f = fract(x);
  vec2 u = f * f * (3.0 - 2.0 * f);
  return mix(mix(hash12(i), hash12(i + vec2(1.0, 0.0)), u.x), mix(hash12(i + vec2(0.0, 1.0)), hash12(i + vec2(1.0, 1.0)), u.x), u.y);
}
float patches(vec2 x) {
  const mat2 r1 = mat2(0.8, -0.6, 0.6, 0.8);
  const mat2 r2 = mat2(-0.6, -0.8, 0.8, -0.6);
  return 0.55 * valueNoise(x)
       + 0.30 * valueNoise(r1 * (x * 2.7) + vec2(17.3, 9.1))
       + 0.15 * valueNoise(r2 * (x * 7.3) + vec2(41.7, 23.4));
}
// Domain-warped organic multi-scale sea-foam breakup (eliminates periodic diagonal stripes at 80-300 m altitude)
float foamLace(vec2 p) {
  const mat2 r1 = mat2(0.80, -0.60, 0.60, 0.80);
  const mat2 r2 = mat2(-0.36, 0.93, -0.93, -0.36);
  const mat2 r3 = mat2(0.54, 0.84, -0.84, 0.54);
  // Multi-directional coordinate domain warp to break any periodic crest alignment
  vec2 warp = vec2(
    valueNoise(p * 0.029 + vec2(3.7, 11.9)) - 0.5,
    valueNoise(r1 * (p * 0.037) + vec2(27.1, 5.3)) - 0.5
  ) * 18.0;
  vec2 q = p + warp;
  float n1 = valueNoise(q * 0.21);
  float n2 = valueNoise(r1 * (q * 0.67) + vec2(11.3, 5.7));
  float n3 = valueNoise(r2 * (q * 1.85) - vec2(4.1, 19.2));
  float n4 = valueNoise(r3 * (q * 4.30) + vec2(31.7, 13.4));
  float ridged = 1.0 - abs(n2 * 2.0 - 1.0);
  return clamp(0.32 * n1 + 0.30 * ridged + 0.24 * n3 + 0.14 * n4, 0.0, 1.0);
}

// The clouds a reflected ray sees, from the frame's own clouds (their resolve, in the sky's units, premultiplied by
// their opacity): the direction is taken to the screen, and read there smeared along the screen's vertical by the
// spread the waves' slopes give the reflection (sigma, rad). How much of it the screen holds in .w (0 off it).
vec4 reflectedClouds(const vec3 r, const float sigma, const float distM, out float onScreen) {
  onScreen = 0.0;
  vec4 clip = P_projection * (P_view * vec4(r, 0.0));
  if (clip.w <= 1e-6) return vec4(0.0);
  vec2 uv = clip.xy / clip.w * 0.5 + 0.5;
  vec2 inside = min(uv, 1.0 - uv);
  onScreen = smoothstep(0.0, 0.04, min(inside.x, inside.y));
  if (onScreen <= 0.0) return vec4(0.0);
  float pixelsPerRadian = 0.5 * P_screen.y * abs(P_projection[1][1]);
  float spread = min(2.0 * sigma * pixelsPerRadian, 0.25 * P_screen.y);
  vec2 pixel = uv * P_screen.xy;
  // Single tap when reflection blur is sub-5px or distant (>14 km); 3 IGN-jittered Gaussian taps closer up
  // (cloudsResolved is already smoothly resolved from 1/4-res raymarch).
  if (spread < 5.0 || distM > 14000.0) {
    vec2 at = clamp(pixel, vec2(0.5), P_screen.xy - 0.5);
    return texture(cloudsResolved, at / P_alloc.zw);
  }
  float jitter = interleavedGradientNoise(gl_FragCoord.xy) - 0.5;
  vec4 sum = vec4(0.0);
  float total = 0.0;
  for (int i = -1; i <= 1; ++i) {
    float f = (float(i) + 0.5 * jitter) * 0.85;
    float w = exp(-2.0 * f * f);
    vec2 at = clamp(pixel + vec2(0.15 * spread * ((i & 1) == 0 ? 0.5 : -0.5), f * spread), vec2(0.5), P_screen.xy - 0.5);
    sum += w * texture(cloudsResolved, at / P_alloc.zw);
    total += w;
  }
  return sum / total;
}

// erfc (Abramowitz & Stegun 7.1.26, to 1.5e-7) and its inverse on (0, 1] (Giles 2010's single-precision erfinv)
float erfcApprox(const float x) {
  float z = abs(x), t = 1.0 / (1.0 + 0.3275911 * z);
  float y = t * (0.254829592 + t * (-0.284496736 + t * (1.421413741 + t * (-1.453152027 + t * 1.061405429)))) * exp(-z * z);
  return x >= 0.0 ? y : 2.0 - y;
}
float erfinvApprox(const float x) {
  float w = -log(max((1.0 - x) * (1.0 + x), 1e-30)), p;
  if (w < 5.0) {
    w -= 2.5;
    p = 2.81022636e-08;
    p = 3.43273939e-07 + p * w; p = -3.5233877e-06 + p * w; p = -4.39150654e-06 + p * w; p = 0.00021858087 + p * w;
    p = -0.00125372503 + p * w; p = -0.00417768164 + p * w; p = 0.246640727 + p * w; p = 1.50140941 + p * w;
  } else {
    w = sqrt(w) - 3.0;
    p = -0.000200214257;
    p = 0.000100950558 + p * w; p = 0.00134934322 + p * w; p = -0.00367342844 + p * w; p = 0.00573950773 + p * w;
    p = -0.0076224613 + p * w; p = 0.00943887047 + p * w; p = 1.00167406 + p * w; p = 2.83297682 + p * w;
  }
  return p * x;
}

// Highlights rolled off rather than clipped at white
vec3 shoulder(vec3 x) {
  const float knee = 0.7;
  return mix(x, knee + (1.0 - knee) * (1.0 - exp(-(x - knee) / (1.0 - knee))), step(knee, x));
}

// Clear open-ocean water (deep Pacific/Atlantic cobalt-azure volume scattering; avoids muddy brown-olive washout)
const vec3 DEEP_REFLECTANCE = vec3(0.0020, 0.0255, 0.0960);
const vec3 FLOOR_DEPTH = vec3(3.0, 11.0, 16.0);

// Smith's masking for a Beckmann distribution (Walter et al. 2007's rational fit): a slope variance seen at a cosine
float smithLambda(const float cosTheta, const float sigmaSq) {
  float c = clamp(cosTheta, 1e-4, 0.9999);
  float v = c / sqrt((1.0 - c * c) * 2.0 * sigmaSq);
  return v >= 1.6 ? 0.0 : (1.0 - 1.259 * v + 0.396 * v * v) / (3.535 * v + 2.181 * v * v);
}

// The sun reflected by a sea whose slopes, round the frame (tx, ty, n), have variances sigmaSq: radiance per unit of
// the sun's illuminance (Bruneton et al. 2010, eq. 13: the slope distribution at the half vector, its Fresnel, its
// masking; the cosine to the sun included)
float reflectedSun(const vec3 l, const vec3 v, const vec3 n, const vec3 tx, const vec3 ty, const vec2 sigmaSq) {
  vec3 h = normalize(l + v);
  float zh = dot(h, n), zl = dot(l, n), zv = dot(v, n);
  if (zh <= 0.0 || zl <= 0.0) return 0.0;
  float zetaX = dot(h, tx) / zh, zetaY = dot(h, ty) / zh;
  float p = exp(-0.5 * (zetaX * zetaX / sigmaSq.x + zetaY * zetaY / sigmaSq.y)) / (2.0 * PI * sqrt(sigmaSq.x * sigmaSq.y));
  // the variance in the plane of each direction
  vec2 lt = vec2(dot(l, tx), dot(l, ty)), vt = vec2(dot(v, tx), dot(v, ty));
  float sigmaL = dot(lt * lt, sigmaSq) / max(dot(lt, lt), 1e-8);
  float sigmaV = dot(vt * vt, sigmaSq) / max(dot(vt, vt), 1e-8);
  float c = 1.0 - dot(v, h);
  float fresnel = 0.02 + 0.98 * c * c * c * c * c;
  zv = max(zv, 0.01);
  return fresnel * p / ((1.0 + smithLambda(zl, sigmaL) + smithLambda(zv, sigmaV)) * zv * zh * zh * zh * zh * 4.0);
}

// The Fresnel reflectance averaged over the slopes seen at a cosine, sigma the slopes' deviation in the view's plane
// (Bruneton et al. 2010's fit, over Schlick's 0.02 at normal incidence)
float meanFresnel(const float cosThetaV, const float sigmaV) {
  float c = clamp(cosThetaV, 0.0, 1.0);
  return 0.02 + 0.98 * pow(1.0 - c, 5.0 * exp(-2.69 * sigmaV)) / (1.0 + 22.7 * pow(sigmaV, 1.5));
}

void main() {
  vec2 uv = gl_FragCoord.xy / P_screen.xy;
  vec4 hv = P_inverseProjection * vec4(uv * 2.0 - 1.0, 1.0, 1.0);
  vec3 d = normalize(mat3(P_inverseView) * normalize(hv.xyz / hv.w));

  // the ray meets the ellipsoid: in its unit sphere, |o + t D|^2 = 1 with c = |o|^2 - 1 worked out in doubles (the
  // eye's height in it, which floats lose near the ground); the nearer root in the form that keeps it
  vec3 o = P_oceanEye.xyz, ds = d * P_oceanRadii.xyz;
  float c = P_oceanEye.w, a = dot(ds, ds), b = dot(o, ds);
  float disc = b * b - a * c;
  bool hit = c > 0.0 && b < 0.0 && disc >= 0.0;
  // near the eye, the grid's own point (a wave's crest may stand against the sky over the horizon); farther, the ray's
  bool geometry = length(vSurface) < OCEAN_REACH && vMiss < 1e-4;
  if (!geometry && !hit) discard;
  vec3 p = geometry ? vSurface : (c / (-b + sqrt(disc))) * d; // the undisplaced point, from the eye (m)
  vec3 q = geometry ? vPosition : p;                          // the point seen
  float t = length(q);
  d = q / t;

  // where it is: the GEBCO map (row 0 north, longitude from -180 at its left edge), its slope of uv across the pixel
  // unwrapped at the date line
  vec3 ecef = P_camera.xyz + p;
  float lon = atan(ecef.y, ecef.x);
  float lat = atan(ecef.z, 0.99330562 * length(ecef.xy)); // geodetic (1 - e^2)
  vec2 mapUv = vec2(lon / (2.0 * PI) + 0.5, 0.5 - lat / PI);
  vec2 mapDx = dFdx(mapUv), mapDy = dFdy(mapUv);
  mapDx.x -= round(mapDx.x);
  mapDy.x -= round(mapDy.x);
  vec2 sea = textureGrad(seaMap, mapUv, mapDx, mapDy).rg;
  // (generous: a texel that is partly sea is sea, and the terrain's depth test draws the coast where land rises)
  float water = smoothstep(0.02, 0.3, sea.g);
  if (water <= 0.0) discard;
  float seaDepth = seaDepthAt(sea.r);
  bool shoreKnown;
  float shore = shoreSigned(p, shoreKnown);
  // near the eye the shore map draws the coast: its signed distance is smooth where the terrain's mesh steps by its
  // elevation texels (the bay's flats, cut in jagged polygons from a few kilometres up)
  if (shoreKnown) {
    water *= smoothstep(-3.0, 3.0, shore);
    if (water <= 0.0) discard;
  }
  float depth = min(seaDepth, OCEAN_BEACH_SLOPE * shore); // (the waves' depth: the beach's near the shore, ocean.glsl)

  // depth-tested a few metres below sea level: between the terrain's sea floor (world::setSeaFloorDepth, further down)
  // and its land (above sea level, however low) - the shore is where the terrain rises out of the water. (Tested a
  // few metres above it, the sea flooded every coast lower than that: the Netherlands, the Everglades, the bay's
  // marshes.)
  // the local frame: up the ellipsoid's normal; the waves' plane's axes laid on it
  vec3 up = normalize(ecef * P_oceanRadii.xyz * P_oceanRadii.xyz);
  float geomFade = geometry ? (1.0 - smoothstep(0.65 * OCEAN_REACH, 0.96 * OCEAN_REACH, length(vSurface))) : 0.0;
  // (the waves near the eye: their own surface, half a metre down - a vehicle's hull under the water stays under it)
  vec3 tested;
  if (shoreKnown) {
    // (where the shore map draws the coast, tested a metre and a half above the water: only relief hides it - a cliff,
    // a levee - not the terrain's mesh stepping between its land and its sea floor)
    tested = (geometry ? q : p) + up * 1.5;
  } else if (geometry) {
    // Near the camera (t <= 0.5*OCEAN_REACH), write exact 3-D displaced wave depth q so real FFT waves
    // physically rise, fall, and lap across ship/carrier waterlines; beyond 0.5*OCEAN_REACH descend smoothly
    // to seaFloorDepth/2 to match the far-field ellipsoid ray depth with zero seam.
    tested = q - up * mix(0.0, max(-P_oceanRadii.w, 0.5), smoothstep(0.5 * OCEAN_REACH, OCEAN_REACH, t));
  } else {
    float cr = c + 2.0 * P_oceanRadii.w * P_oceanRadii.x;
    float discr = b * b - a * cr;
    tested = (discr > 0.0 ? cr / (-b + sqrt(discr)) : t) * d;
  }
  vec4 clip = P_projection * (P_view * vec4(tested, 1.0));
  gl_FragDepth = clamp(clip.z / clip.w, 0.0, 1.0);
  vec3 tx = normalize(P_oceanU.xyz - dot(P_oceanU.xyz, up) * up);
  vec3 ty = cross(up, tx);
  if (dot(ty, P_oceanV.xyz) < 0.0) ty = -ty;

  // the waves: each cascade's slopes at the pixel's footprint (LEAN), and the whole tile's variance (the top level),
  // what Cox & Munk measure beyond what the cascades resolve. Skip fully sub-pixel cascades beyond 20/80 km (where
  // meanSlope -> 0 and variance_k cancels resolved_k identically) and use the exact far-field whitecap limit beyond
  // 15 km (0.5 * erfc(-erfinv(1 - 2*cover)) == cover, skipping 6 foamMap fetches + erfinv/erfc; VIS-M12b).
  vec2 plane = vec2(dot(p, P_oceanU.xyz), dot(p, P_oceanV.xyz));
  vec2 planeDx = dFdx(plane), planeDy = dFdy(plane);
  vec2 meanSlope = vec2(0.0), variance = vec2(0.0), resolved = vec2(0.0);
  float foam = 0.0;
  float fftFoam = 0.0;
  float divMean = 0.0, divVariance = 0.0, divWhole = 0.0; // the displacement's divergence: here, and over the tiles
  bool farSea = (t > 9500.0);
  for (int k = 0; k < OCEAN_CASCADES; ++k) {
    if ((k == 2 && t > 8000.0) || (k == 1 && t > 38000.0)) break;
    float cFade = (k == 2) ? (1.0 - smoothstep(5200.0, 8000.0, t))
                : ((k == 1) ? (1.0 - smoothstep(28000.0, 38000.0, t)) : 1.0);
    float tile = P_cascade[k].x;
    vec3 at = vec3(P_cascadePhase[k].xy + plane / tile, float(k));
    vec2 gx = planeDx / tile, gy = planeDy / tile;
    vec4 s = textureGrad(slopeMap, at, gx, gy);
    float shallow = shallowAttenuation(k, depth) * cFade;
    s *= vec4(shallow, shallow, shallow * shallow, shallow * shallow);
    meanSlope += s.xy;
    // (the variance only where the pixel holds a texel or more: magnified, the bilinear filter's mean of squares less
    // the square of its mean is a ripple at the texels' own spacing, and the glints near the eye came out as squares)
    float texels = max(length(gx), length(gy)) * float(OCEAN_MAP_SIZE);
    variance += max(s.zw - s.xy * s.xy, vec2(0.0)) * smoothstep(0.5, 1.5, texels);
    resolved += textureLod(slopeMap, vec3(0.5, 0.5, float(k)), 8.0).zw * shallow * shallow;
    if (!farSea) {
      vec4 fm = textureGrad(foamMap, at, gx, gy);
      fftFoam = max(fftFoam, fm.r * shallow * (k == 0 ? 0.85 : (k == 1 ? 1.0 : 0.72)));
      divMean += fm.z * shallow;
      divVariance += max(fm.w - fm.z * fm.z, 0.0) * shallow * shallow;
      divWhole += textureLod(foamMap, vec3(0.5, 0.5, float(k)), 8.0).w * shallow * shallow;
    }
  }
  // the sea is not the same everywhere: patches of rougher and smoother water kilometres across (gusts, slicks) -
  // plus medium-scale gust modulation so FFT wave tiles never repeat in visible bands at 80-300 m altitude
  vec2 fromAnchor = P_cascadePhase[0].zw + plane;
  float midGust = 1.0;
  if (t < 14000.0) {
    float midFade = 1.0 - smoothstep(10000.0, 14000.0, t);
    midGust = mix(1.0, mix(0.84, 1.16, patches(fromAnchor / 310.0 + vec2(13.7, 29.1))), midFade);
  }
  float rough = mix(0.68, 1.32, smoothstep(0.2, 0.8, patches(fromAnchor / 9000.0))) * midGust;
  meanSlope *= rough;
  // Near-field multi-directional capillary micro-ripples (two rotated incommensurate layers, zero linear banding)
  float nearCap = 1.0 - smoothstep(250.0, 2600.0, t);
  if (nearCap > 0.01) {
    const mat2 rotA = mat2(0.8829, -0.4695, 0.4695, 0.8829);   // +28 deg
    const mat2 rotB = mat2(0.7986,  0.6018, -0.6018, 0.7986);  // -37 deg
    float cw = cos(OCEAN_WIND_ANGLE), sw = sin(OCEAN_WIND_ANGLE);
    vec2 wPos = vec2(fromAnchor.x * cw + fromAnchor.y * sw, -fromAnchor.x * sw + fromAnchor.y * cw);
    vec2 capUvA = rotA * (wPos * 0.43) - vec2(OCEAN_TIME * 1.25, OCEAN_TIME * 0.31);
    vec2 capUvB = rotB * (wPos * 0.71) - vec2(OCEAN_TIME * 0.85, -OCEAN_TIME * 0.52);
    float a0 = valueNoise(capUvA);
    float b0 = valueNoise(capUvB);
    vec2 gA = vec2(valueNoise(capUvA + vec2(0.18, 0.0)) - a0, valueNoise(capUvA + vec2(0.0, 0.18)) - a0);
    vec2 gB = vec2(valueNoise(capUvB + vec2(0.18, 0.0)) - b0, valueNoise(capUvB + vec2(0.0, 0.18)) - b0);
    vec2 gW = (transpose(rotA) * gA * 0.62 + transpose(rotB) * gB * 0.38);
    meanSlope += vec2(gW.x * cw - gW.y * sw, gW.x * sw + gW.y * cw) * (0.26 * nearCap);
  }
  // (at least a quarter of Cox & Munk's: the capillaries finer than the smallest cascade are always there - with none,
  // the glints near the eye were the smallest cascade's texels, magnified into squares)
  vec2 sigmaSq = (variance + max(OCEAN_COX_MUNK - resolved, 0.25 * OCEAN_COX_MUNK)) * rough * rough + 2e-5;
  // Breaking-crest whitecaps + domain-warped organic cellular breakup (zero periodic diagonal foam stripes,
  // and strictly zero whitecaps below the Monahan 3.5 m/s breaking threshold on Beaufort 0-2 calm seas!)
  {
    float cover = clamp(P_oceanFoam.w * rough * rough, 0.0, 0.32);
    if (cover <= 1e-5) {
      foam = 0.0;
    } else if (farSea) {
      foam = cover * 0.85;
    } else {
      float statFoam = 0.0;
      float threshold = -sqrt(2.0 * max(divWhole, 1e-8)) * erfinvApprox(1.0 - 2.0 * cover);
      float local = sqrt(2.0 * (divVariance + 0.05 * divWhole + 1e-8));
      statFoam = 0.5 * erfcApprox((divMean - threshold) / local);
      // Multi-directional domain-warped coordinates decorrelate FFT cascade tile periodicity at 80-300 m altitude
      float cw = cos(OCEAN_WIND_ANGLE), sw = sin(OCEAN_WIND_ANGLE);
      vec2 windDrift = vec2(cw, sw) * (OCEAN_TIME * 0.38);
      vec2 foamCoord = fromAnchor - windDrift;
      // Incommensurate rotated macro breakup (wavelengths 43 m & 109 m, non-aligned with wind/FFT axes)
      const mat2 rotM1 = mat2(0.7986, -0.6018, 0.6018, 0.7986);
      const mat2 rotM2 = mat2(-0.2924, 0.9563, -0.9563, -0.2924);
      float macroA = valueNoise(rotM1 * (foamCoord / 43.0) + vec2(7.3, 19.4));
      float macroB = valueNoise(rotM2 * (foamCoord / 109.0) + vec2(41.2, 11.8));
      float macroPatch = mix(0.28, 1.38, smoothstep(0.18, 0.84, 0.58 * macroA + 0.42 * macroB));
      float nearLace = 1.0 - smoothstep(1800.0, 9500.0, t);
      float foamGate = smoothstep(0.0, 0.0015, cover);
      float rawCrest = max(statFoam, smoothstep(0.18, 0.76, fftFoam) * 0.82 * foamGate);
      // Skip 6x valueNoise in foamLace on ~88% of dark unbreaking water pixels where rawCrest*macroPatch <= 0.17
      // (mathematically identical: 0.17 * 1.60 = 0.272 < 0.28 smoothstep floor -> crispFoam == 0.0).
      float crispFoam = 0.0;
      float crestScaled = rawCrest * macroPatch;
      if (crestScaled > 0.17) {
        float lace = (nearLace > 0.01) ? foamLace(foamCoord) : 0.52;
        crispFoam = smoothstep(0.28, 0.82, crestScaled * mix(1.0, 0.35 + 1.25 * lace, nearLace));
      }
      // Organic meandering sea-foam wisps: skip 12x valueNoise whenever wind <= 6.5 m/s, distant, or macroA <= 0.55.
      float wisp = 0.0;
      if (OCEAN_WIND_SPEED > 6.5 && nearLace > 0.01 && macroA > 0.55) {
        vec2 wispWarp = vec2(
          patches(fromAnchor / 53.0 + vec2(5.1, 17.3)) - 0.5,
          patches(fromAnchor / 67.0 + vec2(23.9, 2.7)) - 0.5
        ) * 34.0;
        float wispCell = foamLace((foamCoord + wispWarp) * 0.65);
        wisp = smoothstep(0.72, 0.92, wispCell) * smoothstep(0.55, 0.86, macroA)
             * clamp((OCEAN_WIND_SPEED - 6.5) / 9.0, 0.0, 1.0) * 0.14 * nearLace;
      }
      foam = clamp(max(crispFoam, wisp), 0.0, 0.92);
    }
  }
  // the surf: waves break where the water is shallower than about 0.8 of their height (Miche; McCowan's 0.78), in lines
  // along the depth's contours - along the shore - running in towards it, broken up along their length
  {
    float hs = P_oceanGrid.w;
    float zone = shore < 1e8 ? 1.0 - smoothstep(0.4 * hs, 1.3 * hs, depth) : 0.0; // (only where the shore is known)
    if (zone > 0.0 && hs > 0.05) {
      // only on a shore open to the sea, where the swell comes in: 400 m out from the shore (down the distance's
      // gradient) the water still deepens - in a harbour, a lagoon or behind a breakwater it meets the far shore
      // first, and the water there is calm (Pillar Point's harbour was ringed with surf)
      float gx = shoreDistance(p + tx * 15.0) - shore, gy = shoreDistance(p + ty * 15.0) - shore;
      vec3 out_ = normalize(tx * gx + ty * gy + up * 1e-6);
      float ahead = shoreDistance(p + out_ * 400.0);
      zone *= smoothstep(150.0, 350.0, min(ahead, 1e4) - shore);
    }
    if (zone > 0.0 && hs > 0.05) {
      float phase = depth / (0.35 * hs) + OCEAN_TIME * 0.12 + 0.8 * patches(fromAnchor / 90.0);
      // (each breaker's crest a bright line trailing a fading wash shoreward of it; broken along its length; at the
      // very edge the swash, patchy white water)
      float f = fract(phase);
      float line = smoothstep(0.0, 0.08, f) * (1.0 - smoothstep(0.08, 0.6, f));
      float broken = smoothstep(0.35, 0.75, patches(fromAnchor / 30.0 + vec2(0.0, OCEAN_TIME * 0.25)));
      float swash = 0.6 * smoothstep(0.3, 0.8, patches(fromAnchor / 12.0 - vec2(OCEAN_TIME * 0.2, 0.0)));
      float spread = smoothstep(0.0, 0.4 * hs, depth);
      foam = max(foam, zone * mix(swash, 0.9 * line * broken, spread));
    }
  }
  vec3 n = normalize(up - meanSlope.x * tx - meanSlope.y * ty);

  // Real-world aircraft carrier shadows + 3-D FFT wave-conforming Kelvin V-wake, bow spray & aerated
  // turquoise-emerald propwash evaluated natively on the displaced ocean surface (ZERO flat clipping quads!).
  float carrierSunShadow = 1.0;
  float carrierSkyAo = 1.0;
  float carrierWakeFoam = 0.0;
  float carrierAeroPlume = 0.0;
  int nCarriers = int(P_carrierCount.x + 0.5);
  if (nCarriers > 0 && t < 18000.0) {
    vec2 wakeSlopeAdd = vec2(0.0);
    for (int ci = 0; ci < 4; ++ci) {
      if (ci >= nCarriers) break;
      vec3 rel = q - P_carrierPos[ci].xyz;
      if (dot(rel, rel) > 1400.0 * 1400.0) continue;

      vec3 cFwd = P_carrierFwd[ci].xyz;
      vec3 cRgt = P_carrierRight[ci].xyz;
      vec3 cUp  = normalize(cross(cRgt, cFwd)); // ship +x fwd, +y stbd -> cross(rgt, fwd) = +up
      float halfL   = max(P_carrierFwd[ci].w, 80.0);
      float hullHB  = max(P_carrierRight[ci].w, 12.0);
      float deckHB  = max(P_carrierDims[ci].x, hullHB + 8.0);
      float deckH   = max(P_carrierDims[ci].y, 12.0);
      float islX    = P_carrierDims[ci].z;
      float islY    = P_carrierDims[ci].w;
      float shipSpd = max(P_carrierPos[ci].w, 0.0);

      float sx = dot(rel, cFwd);
      float sy = dot(rel, cRgt);
      float sz = dot(rel, cUp);

      // 1. Analytical sunlit carrier shadow on the ocean surface (only inside plausible ~260 m shadow reach)
      vec3 sunShip = vec3(dot(sunDirection, cFwd), dot(sunDirection, cRgt), dot(sunDirection, cUp));
      if (sunShip.z > 0.015 && abs(sx) < halfL + 260.0 && abs(sy) < deckHB + 260.0) {
        vec3 ro = vec3(sx, sy, sz);
        vec3 invD = 1.0 / (sunShip + sign(sunShip + 1e-6) * 1e-5);
        // Helper: soft penumbra ray-AABB shadow factor (0 = full umbra, 1 = sunlit)
        float vis = 1.0;
        // Box A: Main hull body
        vec3 bMin0 = vec3(-halfL, -hullHB, -2.0);
        vec3 bMax0 = vec3(halfL * 0.96, hullHB, deckH * 0.80);
        vec3 t0a = (bMin0 - ro) * invD;
        vec3 t1a = (bMax0 - ro) * invD;
        float tEnter0 = max(max(min(t0a.x, t1a.x), min(t0a.y, t1a.y)), min(t0a.z, t1a.z));
        float tExit0  = min(min(max(t0a.x, t1a.x), max(t0a.y, t1a.y)), max(t0a.z, t1a.z));
        if (tExit0 > max(tEnter0, 0.0)) {
          float pen = smoothstep(0.0, 4.5, tExit0 - max(tEnter0, 0.0));
          vis = min(vis, mix(1.0, 0.14, pen));
        }
        // Box B: Overhanging flight deck & angled sponson
        vec3 bMin1 = vec3(-halfL, -deckHB * 1.04, deckH * 0.72);
        vec3 bMax1 = vec3(halfL,   deckHB * 0.92, deckH + 1.2);
        vec3 t0b = (bMin1 - ro) * invD;
        vec3 t1b = (bMax1 - ro) * invD;
        float tEnter1 = max(max(min(t0b.x, t1b.x), min(t0b.y, t1b.y)), min(t0b.z, t1b.z));
        float tExit1  = min(min(max(t0b.x, t1b.x), max(t0b.y, t1b.y)), max(t0b.z, t1b.z));
        if (tExit1 > max(tEnter1, 0.0)) {
          float pen = smoothstep(0.0, 3.8, tExit1 - max(tEnter1, 0.0));
          vis = min(vis, mix(1.0, 0.16, pen));
        }
        // Box C: Starboard island superstructure & radar mast
        vec3 bMin2 = vec3(islX - 28.0, islY - 6.0, deckH);
        vec3 bMax2 = vec3(islX + 24.0, islY + 6.5, deckH + 34.0);
        vec3 t0c = (bMin2 - ro) * invD;
        vec3 t1c = (bMax2 - ro) * invD;
        float tEnter2 = max(max(min(t0c.x, t1c.x), min(t0c.y, t1c.y)), min(t0c.z, t1c.z));
        float tExit2  = min(min(max(t0c.x, t1c.x), max(t0c.y, t1c.y)), max(t0c.z, t1c.z));
        if (tExit2 > max(tEnter2, 0.0)) {
          float pen = smoothstep(0.0, 5.0, tExit2 - max(tEnter2, 0.0));
          vis = min(vis, mix(1.0, 0.22, pen));
        }
        carrierSunShadow = min(carrierSunShadow, vis);
      }

      // Hull waterline half-beam hw(sx) matching CarrierVisuals::hullHalfBeamForClass exactly
      float fwdKnee = halfL * 0.45;
      float aftKnee = -halfL * 0.62;
      float hw = hullHB;
      if (sx > fwdKnee) {
        float u = clamp((sx - fwdKnee) / max(halfL - fwdKnee, 1.0), 0.0, 1.0);
        float entry = u * u * (1.75 - 0.75 * u);
        hw = max(1.15, hullHB * (1.0 - 0.945 * entry));
      } else if (sx < aftKnee) {
        float u = clamp((aftKnee - sx) / max(halfL + aftKnee, 1.0), 0.0, 1.0);
        float run = u * u * (1.55 - 0.55 * u);
        hw = hullHB * (1.0 - 0.38 * run);
      }

      // Sky ambient occlusion directly under the overhanging flight deck sponson & tight waterline contact shadow
      float distOutHull = abs(sy) - hw;
      float underX = smoothstep(-halfL - 10.0, -halfL + 6.0, sx) * (1.0 - smoothstep(halfL - 6.0, halfL + 10.0, sx));
      float underY = 1.0 - smoothstep(hullHB * 0.85, deckHB + 12.0, abs(sy));
      float contactAo = underX * exp(-max(distOutHull, 0.0) * 0.22);
      carrierSkyAo = min(carrierSkyAo, mix(1.0, 0.38, max(underX * underY * 0.82, contactAo * 0.92)));

      // 2. Photorealistic 3-D wave-riding ship wake + ambient sea-state waterline wave-slap meniscus
      float spd01 = smoothstep(0.5, 11.5, shipSpd);
      float slap01 = smoothstep(0.05, 0.48, P_oceanGrid.w) * 0.85;
      if ((spd01 > 0.01 || slap01 > 0.01) && sx < halfL + 26.0 && sx > -halfL - 680.0 && abs(sy) < 340.0) {
        // Exact algebraic wake-envelope pre-test: skips all noise evaluations outside active footprint
        float distOut = distOutHull;
        float behindBow = max(0.0, halfL * 0.92 - sx);
        float kelvinY = hw * 0.35 + behindBow * 0.3535; // tan(19.47 deg) = 0.3535
        float dKelvin = abs(abs(sy) - kelvinY);
        float kWidth = 6.5 + 0.042 * behindBow;
        float aftStern = -halfL - sx; // > 0 behind stern transom
        float spreadW = hullHB * (0.78 + 0.0028 * max(aftStern, 0.0));
        bool inBowOrHull = (sx > -halfL - 8.0 && sx < halfL + 19.0 && distOut < 28.0);
        bool inKelvin = (spd01 > 0.01 && behindBow > 8.0 && dKelvin < 2.6 * kWidth);
        bool inStern = (spd01 > 0.01 && aftStern > -14.0 && abs(sy) < 2.6 * spreadW);
        if (inBowOrHull || inKelvin || inStern) {
          float adv = OCEAN_TIME * max(shipSpd, 0.8);
          vec2 advUv = vec2(sx + adv * 0.88, sy) * 0.55;
          // Single shared domain-warped multi-octave wake froth
          const mat2 wRot1 = mat2(0.80, -0.60, 0.60, 0.80);
          const mat2 wRot2 = mat2(-0.36, 0.93, -0.93, -0.36);
          vec2 wWarp = vec2(
            valueNoise(advUv * 0.042 + vec2(3.7, 11.9)) - 0.5,
            valueNoise(wRot1 * (advUv * 0.055) + vec2(27.1, 5.3)) - 0.5
          ) * 14.0;
          vec2 wq = advUv + wWarp;
          float wn1 = valueNoise(wq * 0.24);
          float wn2 = valueNoise(wRot1 * (wq * 0.72) + vec2(11.3, 5.7));
          float wn3 = valueNoise(wRot2 * (wq * 2.15) - vec2(4.1, 19.2));
          float wRidged = 1.0 - abs(wn2 * 2.0 - 1.0);
          float fineLace = clamp(0.30 * wn1 + 0.36 * wRidged + 0.34 * wn3, 0.0, 1.0);
          float eddy = 0.62 * valueNoise(vec2(sx * 0.045 + adv * 0.05, sy * 0.085)) + 0.38 * wn1;
          float medLace = clamp(0.52 * wn1 + 0.48 * wRidged, 0.0, 1.0);
          float outsideHull = smoothstep(-1.5, 0.8, distOut);

          // A. Breaking bow stem wave, hull-rub collar & ambient swell wave-slap meniscus at 0+ knots
          float bowSpray = 0.0;
          float hullRub = 0.0;
          float slapCollar = 0.0;
          if (inBowOrHull) {
            float alongHull = smoothstep(-halfL - 3.0, -halfL + 8.0, sx) * (1.0 - smoothstep(halfL - 4.0, halfL + 3.0, sx));
            // Subtle organic swell wave-slap whitewater meniscus hugging the steel hull even at zero speed
            float slapBand = exp(-max(distOut, 0.0) * 0.68) * smoothstep(-1.2, 0.5, distOut);
            float slapWave = 0.55 + 0.45 * sin(sx * 0.21 - OCEAN_TIME * 1.45 + eddy * 4.0);
            slapCollar = alongHull * slapBand * slapWave * smoothstep(0.34, 0.82, 0.62 * fineLace + 0.38 * medLace) * slap01;

            if (spd01 > 0.01) {
              float bowZone = smoothstep(halfL * 0.52, halfL * 0.96, sx) * (1.0 - smoothstep(halfL + 1.5, halfL + 13.0, sx));
              float bowBand = exp(-max(distOut, 0.0) * 0.24) * smoothstep(-2.5, 0.8, distOut + 1.4);
              bowSpray = bowZone * bowBand * smoothstep(0.18, 0.74, 0.62 * fineLace + 0.38 * medLace) * 1.05;

              hullRub = alongHull * outsideHull * exp(-max(distOut, 0.0) * 0.34)
                      * smoothstep(0.24, 0.78, 0.65 * fineLace + 0.35 * eddy) * 0.78;
            }
          }

          // C. Authentic Lord Kelvin 19.47 deg divergent V-wake:
          //    Driven primarily by wave-slope surface normal ripples (sun/sky specular wave train) with only
          //    delicate broken organic cusp whitewater near the bow shoulder — ZERO straight parallel white beams!
          float kelvinFoam = 0.0;
          if (inKelvin) {
            float kNarrow = 4.2 + 0.032 * behindBow;
            float kEnv = exp(-pow(dKelvin / kNarrow, 2.0)) * smoothstep(14.0, 58.0, behindBow) * exp(-behindBow / 460.0);
            float warpPh = (eddy - 0.5) * 2.8 + (medLace - 0.5) * 1.6;
            float kPhase = (behindBow * 0.19 - abs(sy) * 0.42) + warpPh - OCEAN_TIME * 1.8;
            float kRipple = kEnv * spd01 * (0.115 * cos(kPhase) * (0.65 + 0.35 * medLace));
            vec2 shipFwd2 = vec2(dot(cFwd, tx), dot(cFwd, ty));
            vec2 shipRgt2 = vec2(dot(cRgt, tx), dot(cRgt, ty));
            wakeSlopeAdd += (shipRgt2 * sign(sy) * 0.85 - shipFwd2 * 0.52) * kRipple;
            // Subtle organic broken foam flecks strictly on the breaking outer cusp crest near the ship
            float cuspCrest = smoothstep(0.45, 0.96, sin(kPhase));
            float nearShoulder = exp(-behindBow / 155.0);
            kelvinFoam = kEnv * nearShoulder * cuspCrest
                       * smoothstep(0.56, 0.90, fineLace * 0.72 + medLace * 0.28) * 0.28;
          }

          // D. Stern quad-screw turbulent whitewater & aerated subsurface turquoise bubble plume
          if (inStern) {
            float a = max(aftStern, 0.0);
            float crossEnv = exp(-pow(sy / max(spreadW * 0.92, 4.0), 2.0));
            float sternStart = smoothstep(-8.0, 7.0, aftStern);
            // Subsurface aerated milky turquoise-jade microbubble plume trailing strictly astern of transom
            float plumeDecay = exp(-a / 380.0);
            float plumeTex = smoothstep(0.20, 0.84, 0.55 * eddy + 0.45 * medLace);
            carrierAeroPlume = max(carrierAeroPlume, sternStart * crossEnv * plumeDecay * (0.42 + 0.58 * plumeTex) * spd01);

            // Coherent churning quad-propeller wash + organically decaying lacy foam streaks
            float propL = exp(-pow((sy + hullHB * 0.30) / (4.2 + 0.026 * a), 2.0));
            float propR = exp(-pow((sy - hullHB * 0.30) / (4.2 + 0.026 * a), 2.0));
            float propC = exp(-pow(sy / (6.8 + 0.036 * a), 2.0)) * 0.85;
            float propBand = max(max(propL, propR), propC);
            float nearSternBoil = exp(-a / 130.0) * smoothstep(0.18, 0.76, 0.62 * fineLace + 0.38 * medLace);
            float farFoamStreaks = exp(-a / 340.0) * smoothstep(0.44, 0.86, fineLace * 0.70 + eddy * 0.30) * 0.46;
            float sternFoam = sternStart * propBand * max(nearSternBoil * 0.92, farFoamStreaks);
            carrierWakeFoam = max(carrierWakeFoam, sternFoam * spd01);
          }

          float combinedLocalFoam = max(max(max(bowSpray, hullRub), kelvinFoam) * spd01, slapCollar);
          carrierWakeFoam = max(carrierWakeFoam, combinedLocalFoam);
        }
      }
    }
    if (dot(wakeSlopeAdd, wakeSlopeAdd) > 1e-8) {
      meanSlope += wakeSlopeAdd;
      n = normalize(up - meanSlope.x * tx - meanSlope.y * ty);
    }
    foam = clamp(max(foam, carrierWakeFoam), 0.0, 0.94);
  }

  vec3 nx = normalize(tx - dot(tx, n) * n), ny = cross(n, nx);
  if (dot(ny, ty) < 0.0) ny = -ny;

  // the light at the surface (Bruneton's atmosphere hoisted to ocean.vert for smooth 0.0001%-exact interpolation
  // across the WGS84 sea surface; dimmed by the clouds' shadow and active carrier hull/deck/island shadows)
  vec3 surface = P_camera.xyz + altitudeCorrection + p;
  vec3 skyUnshadowed = vSkyIrrad;
  vec3 skyIrradiance = vSkyIrrad;
  vec3 sunIlluminance = vSunIrrad;
  vec3 sunUnshadowed = sunIlluminance;
  float shadow = P_ocean.w > 0.5 ? cloudSunTransmittance(surface) : 1.0;
  shadow *= carrierSunShadow;
  sunIlluminance *= shadow;
  skyIrradiance *= carrierSkyAo;
  float cosSun = max(dot(up, sunDirection), 0.0);

  vec3 v = -d;
  // the sky reflected about the mean normal, the Fresnel averaged over the slopes in the view's plane (kept above the
  // horizon: a ray reflected into the sea sees the sky just above it)
  vec2 vt = vec2(dot(v, nx), dot(v, ny));
  float sigmaV = sqrt(dot(vt * vt, sigmaSq) / max(dot(vt, vt), 1e-8));
  float fresnel = meanFresnel(dot(v, n), sigmaV);
  vec3 r = reflect(-v, n);
  r = normalize(r + up * max(0.02 - dot(r, up), 0.0));
  vec3 skyTransmittance;
  vec3 sky = GetSkyRadiance(surface * METER_TO_LENGTH_UNIT, r, 0.0, sunDirection, skyTransmittance);
  // the clouds in it: the frame's own where the reflected ray is on the screen (seen from below or edge-on, where
  // the Fresnel makes the reflection count), an overcast's grey underside for the cover where the eye is where it is
  // not (looking down from high up, the sea reflects the zenith - and only 2 % of it)
  float cover = P_ground.z;
  // Crisp clear sky reflection (keeps open-ocean reflections clean azure rather than muddy olive haze)
  vec3 clearZenithTint = vec3(0.18, 0.42, 0.82) * max(dot(skyUnshadowed, vec3(0.3, 0.6, 0.1)), 0.01) / PI;
  vec3 skyClarity = mix(sky, max(sky, clearZenithTint * 0.72), (1.0 - cover) * 0.35 * (1.0 - smoothstep(0.05, 0.45, dot(r, up))));
  vec3 overcast = (sunIlluminance * cosSun + skyIrradiance) * (0.35 / PI);
  vec3 skyCovered = mix(skyClarity, overcast, cover * cover);
  if (P_ocean.w > 0.5 && fresnel >= 0.04 && cover > 0.005 && t < 22000.0) {
    float onScreen;
    vec4 clouds = reflectedClouds(r, sigmaV, t, onScreen);
    onScreen *= 1.0 - smoothstep(9000.0, 22000.0, t);
    sky = mix(skyCovered, skyClarity * (1.0 - clouds.a) + clouds.rgb, onScreen);
  } else {
    sky = skyCovered;
  }

  // Physical wave-distorted analytical ocean reflection & specular occlusion of nearby aircraft carriers:
  // traces the reflected wave ray r against each carrier's hull, flight-deck overhang, and island so the sea
  // holds a real rippling silhouette reflection instead of punching blinding sky/sun glare straight through the ship!
  float carrierSpecVis = 1.0;
  if (nCarriers > 0 && t < 8500.0 && fresnel >= 0.025) {
    float reflCov = 0.0;
    vec3 reflCol = vec3(0.0);
    vec3 ambientShipRad = skyUnshadowed / PI;
    vec3 directShipRad  = sunUnshadowed / PI;
    for (int ci = 0; ci < 4; ++ci) {
      if (ci >= nCarriers) break;
      vec3 rel = q - P_carrierPos[ci].xyz;
      if (dot(rel, rel) > 550.0 * 550.0) continue;
      vec3 cFwd = P_carrierFwd[ci].xyz;
      vec3 cRgt = P_carrierRight[ci].xyz;
      float halfL  = max(P_carrierFwd[ci].w, 80.0);
      float hullHB = max(P_carrierRight[ci].w, 12.0);
      float deckHB = max(P_carrierDims[ci].x, hullHB + 8.0);
      // Fast directional rejection: skip all 3 AABB tests when reflected ray points away from the carrier
      float roY = dot(rel, cRgt);
      float rdY = dot(r, cRgt);
      if ((roY > deckHB + 4.0 && rdY >= 0.0) || (roY < -deckHB - 4.0 && rdY <= 0.0)) continue;
      float roX = dot(rel, cFwd);
      float rdX = dot(r, cFwd);
      if ((roX > halfL + 6.0 && rdX >= 0.0) || (roX < -halfL - 6.0 && rdX <= 0.0)) continue;

      vec3 cUp  = normalize(cross(cRgt, cFwd));
      float deckH  = max(P_carrierDims[ci].y, 12.0);
      float islX   = P_carrierDims[ci].z;
      float islY   = P_carrierDims[ci].w;

      vec3 ro = vec3(roX, roY, dot(rel, cUp));
      vec3 rd = vec3(rdX, rdY, dot(r, cUp));
      vec3 invRd = 1.0 / (rd + sign(rd + 1e-6) * 1e-5);
      vec3 sunShip = vec3(dot(sunDirection, cFwd), dot(sunDirection, cRgt), dot(sunDirection, cUp));

      // Test Hull (Box 0), Overhanging Flight Deck (Box 1), and Starboard Island/Mast (Box 2)
      float bestT = 1e9;
      float bestCov = 0.0;
      vec3 bestAlbedo = vec3(0.16, 0.19, 0.22);
      float bestSunSide = 0.35;
      for (int bi = 0; bi < 3; ++bi) {
        vec3 bMin, bMax;
        if (bi == 0) {
          bMin = vec3(-halfL, -hullHB, -1.5);
          bMax = vec3(halfL * 0.96, hullHB, deckH * 0.78);
        } else if (bi == 1) {
          bMin = vec3(-halfL, -deckHB * 1.02, deckH * 0.70);
          bMax = vec3(halfL,   deckHB * 0.92, deckH + 0.8);
        } else {
          bMin = vec3(islX - 22.0, islY - 6.0, deckH);
          bMax = vec3(islX + 20.0, islY + 6.5, deckH + 34.0);
        }
        vec3 t0 = (bMin - ro) * invRd;
        vec3 t1 = (bMax - ro) * invRd;
        float tEnter = max(max(min(t0.x, t1.x), min(t0.y, t1.y)), min(t0.z, t1.z));
        float tExit  = min(min(max(t0.x, t1.x), max(t0.y, t1.y)), max(t0.z, t1.z));
        if (tExit > max(tEnter, 0.0)) {
          float hitT = max(tEnter, 0.05);
          if (hitT < bestT) {
            bestT = hitT;
            // Rougher waves smear and soften distant carrier reflections physically via sigmaV
            float distFade = exp(-hitT / (165.0 / max(1.0 + 4.5 * sigmaV, 1.0)));
            float thickness = smoothstep(0.0, 2.4 + hitT * sigmaV * 1.4, tExit - max(tEnter, 0.0));
            bestCov = clamp(thickness * distFade, 0.0, 0.94);
            vec3 hitP = ro + rd * hitT;
            float sideSign = (ro.y >= 0.0) ? 1.0 : -1.0;
            float litSide = clamp(sideSign * sunShip.y * 0.85 + max(sunShip.z, 0.0) * 0.25, 0.0, 1.0);
            if (bi == 1 && hitP.z < deckH * 0.84) {
              // Dark shadowed flight-deck underside overhang
              bestAlbedo = vec3(0.055, 0.068, 0.085);
              bestSunSide = 0.06;
            } else if (bi == 2) {
              bestAlbedo = vec3(0.24, 0.27, 0.30);
              bestSunSide = litSide;
            } else {
              // Vertical armored hull darkened near wet waterline
              float hFrac = clamp(hitP.z / max(deckH, 1.0), 0.0, 1.0);
              bestAlbedo = mix(vec3(0.075, 0.090, 0.105), vec3(0.20, 0.23, 0.26), hFrac);
              bestSunSide = litSide * (0.35 + 0.65 * hFrac);
            }
          }
        }
      }
      if (bestCov > reflCov) {
        reflCov = bestCov;
        reflCol = bestAlbedo * (ambientShipRad * 0.65 + directShipRad * bestSunSide * 1.05);
      }
    }
    if (reflCov > 0.005) {
      sky = mix(sky, reflCol, reflCov * 0.92);
      carrierSpecVis = 1.0 - reflCov * 0.96;
    }
    // Physically darken sky reflection tucked directly under the flight deck overhang & hull shadow
    sky *= mix(1.0, 0.42 + 0.58 * carrierSkyAo, 0.92);
  }

  vec3 reflected = fresnel * sky + 1.30 * reflectedSun(sunDirection, v, n, nx, ny, sigmaSq) * sunIlluminance * carrierSpecVis;

  // Light from below: deep cobalt-azure volume scattering + trough-to-crest depth modulation + shallow floor
  vec3 down = (sunIlluminance * cosSun + skyIrradiance) / PI;
  float downLum = dot(down, vec3(0.2126, 0.7152, 0.0722));
  // Keep deep-ocean chromatic scattering authentically cobalt-blue even under warm low afternoon sun
  vec3 waterIrrad = mix(down, vec3(downLum), 0.45);
  // (at most 0.7 of it: the imagery's own water - a photograph of it, mosaicked from different days - showed through
  // shallows as rectangles of another colour with no surface over them)
  vec3 floorSeen = (1.0 - fresnel) * 0.7 * exp(-seaDepth / FLOOR_DEPTH);
  float waveElevNear = clamp(dot(q - p, up) / max(0.45 * P_oceanGrid.w, 0.08), -1.0, 1.5);
  float waveElevFar = clamp(-divMean * 1.1, -0.5, 1.0);
  float waveElev = mix(waveElevFar, waveElevNear, geomFade);
  // Deep troughs stay rich indigo-navy while elevated sunlit wave shoulders shift toward luminous sapphire-teal
  vec3 deepTint = mix(DEEP_REFLECTANCE * vec3(0.62, 0.72, 0.88), DEEP_REFLECTANCE * vec3(0.95, 1.28, 1.18), smoothstep(-0.6, 0.9, waveElev));
  // Aerated subsurface turquoise-emerald propeller bubble plume trailing carriers
  if (carrierAeroPlume > 0.005) {
    vec3 aeratedTurquoise = vec3(0.115, 0.365, 0.395);
    deepTint = mix(deepTint, aeratedTurquoise, clamp(carrierAeroPlume * 0.76, 0.0, 0.80));
  }
  vec3 upwelling = (1.0 - fresnel) * deepTint * waterIrrad * (1.0 - floorSeen);

  // Sunlit wave-crest turquoise subsurface scattering (SSS): combines forward backlit transmission through wave
  // peaks AND top-down thin-crest volume scatter so crests glow translucent emerald-teal from all view angles!
  {
    float crestGeom = geomFade * saturate((dot(q - p, up) + 0.12 * P_oceanGrid.w) / max(0.55 * P_oceanGrid.w, 0.08));
    float crestSlope = saturate(-divMean * 1.45) * (1.0 - smoothstep(2500.0, 12000.0, t));
    float crest = max(crestGeom, crestSlope * 0.72);
    float backlit = pow(max(dot(sunDirection, d), 0.0), 3.0) * pow(0.5 - 0.5 * dot(sunDirection, n), 2.0);
    float grazingFlank = pow(1.0 - max(dot(v, n), 0.0), 1.6);
    float thinCrest = (0.35 + 0.65 * grazingFlank) * (0.28 + 0.72 * max(dot(n, sunDirection), 0.0));
    const vec3 THROUGH = vec3(0.012, 0.32, 0.35); // Authentic emerald-turquoise thin-crest transmission
    float sssFade = 1.0 - smoothstep(0.55 * OCEAN_REACH, OCEAN_REACH * 1.35, t);
    vec3 sssLight = mix(sunIlluminance / PI, waterIrrad, 0.35);
    upwelling += (1.0 - fresnel * 0.75) * crest * (2.2 * backlit + 0.42 * thinCrest) * THROUGH * sssLight * sssFade;
  }

  // Crisp sunlit white sea foam with subtle sky-blue fill so whitecaps pop cleanly against cobalt water
  vec3 foamLight = 0.88 * mix(down, vec3(downLum), 0.30) + vec3(0.03, 0.05, 0.08) * (skyIrradiance / PI);
  vec3 own = mix(reflected + upwelling, foamLight, foam);
  vec3 through = floorSeen * (1.0 - foam);

  // Lit as the land beside it is, using luminance-balanced ocean scaling so warm low-sun P_oceanLight never
  // crushes cobalt-azure deep water and turquoise SSS into muddy olive-brown!
  float seen = dot(vec3(0.2126, 0.7152, 0.0722), through);
  vec3 white = max((sunUnshadowed * cosSun + skyUnshadowed) / PI, vec3(1e-6));
  float lightLum = dot(P_oceanLight.rgb, vec3(0.2126, 0.7152, 0.0722));
  vec3 oceanScale = mix(P_oceanLight.rgb, vec3(lightLum), 0.42);
  vec3 color = own / white * oceanScale;
  {
    // Exact two-scale-height exponential aerial perspective (H_R = 8000 m, H_M = 1200 m) with live Koschmieder betaM
    // fading seamlessly into Bruneton + AgX physical horizon sky radiance (eliminates black sunset & dark-olive noon seams!)
    const vec3 betaR = vec3(5.802e-6, 13.558e-6, 33.100e-6);
    float betaM = max(P_oceanHaze.w, 1.5e-6);
    float cosZenith = max(abs(dot(d, up)), 0.02);
    float eyeAlt = max(P_camera.w, 0.0);
    float dR = eyeAlt / 8000.0;
    float pathR = (dR > 1e-3) ? (t * (1.0 - exp(-dR)) / dR) : (t * (1.0 - 0.5 * dR));
    float dM = eyeAlt / 1200.0;
    float pathM = (dM > 1e-3) ? (t * (1.0 - exp(-dM)) / dM) : (t * (1.0 - 0.5 * dM));
    pathR = min(pathR, 8000.0 / cosZenith);
    pathM = min(pathM, 1200.0 / cosZenith);
    vec3 tauT = betaR * pathR + vec3(betaM * pathM);
    float maxTau = max(tauT.r, max(tauT.g, tauT.b));
    vec3 oceanCol = shoulder(color);
    // Reuse already-fetched Bruneton sky radiance unless mid-range view reflects steeply upward (eliminates ~7.5M 3D LUT fetches/frame!)
    if (maxTau > 0.012) {
      vec3 fex = exp(-tauT);
      vec3 horRad = sky;
      if (maxTau > 0.08 && dot(r, up) > 0.35) {
        vec3 horDir = normalize(d - up * min(dot(d, up), 0.0) + up * 0.014);
        vec3 horT;
        horRad = GetSkyRadiance((P_camera.xyz + altitudeCorrection) * METER_TO_LENGTH_UNIT, horDir, 0.0, sunDirection, horT);
      }
      // Matching physical exponential sky exposure (identical hue/brightness to SkyDome horizon at noon & sunset)
      vec3 horSky = pow(clamp(vec3(1.0) - exp(-5.5 * max(horRad, vec3(0.0))), vec3(0.0), vec3(1.0)), vec3(1.16));
      float horSunEl = dot(up, sunDirection);
      float horDay = smoothstep(-0.14, 0.34, horSunEl);
      vec3 ovHor = mix(vec3(0.014, 0.020, 0.032), vec3(0.24, 0.30, 0.37), horDay);
      float ovW = clamp(cover * cover * 0.90, 0.0, 0.90) * (1.0 - smoothstep(8000.0, 16000.0, eyeAlt));
      horSky = mix(horSky, ovHor, ovW);
      horSky += vec3(0.004, 0.006, 0.014) * (1.0 - horDay);
      // Seamless grazing Fresnel horizon transition without double-shoulder darkening
      float horBlend = smoothstep(0.075, 0.006, max(dot(v, up), 0.0)) * smoothstep(10000.0, 48000.0, t);
      vec3 fexEff = fex * (1.0 - 0.55 * horBlend);
      color = oceanCol * fexEff + horSky * (vec3(1.0) - fexEff) * (1.0 - seen);
    } else {
      color = oceanCol;
    }
  }

  float envBrightness = (P_oceanLight.w > 0.001) ? P_oceanLight.w : 1.0;
  outColor = vec4(color * envBrightness * water, 1.0 - water * (1.0 - seen));
}
