#include "planet_sandbox/renderer.h"
#include "planet_sandbox/sculpt.h"
#include "planet_sandbox/texture.h"
#include "planet_sandbox/planet_visual.h"
#include "planet_sandbox/impact_visual.h"
#include "triangle_coverage.h"
#include "planet_sandbox/surface_mesh.h"
#include "planet_sandbox/celestial_dynamics.h"
#include "planet_sandbox/celestial_optics.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>
#include <atomic>
#include <functional>
#include <mutex>
#include <thread>

namespace planet_sandbox {
namespace {

constexpr double pi = 3.14159265358979323846;
constexpr double half_fov_tangent = 0.41421356237309503;
constexpr double near_plane = 0.05;

int sampling_count(SamplingMode mode) {
    return mode == SamplingMode::Single ? 1 : mode == SamplingMode::SSAA16 ? 16 : 4;
}

Vec2 sample_offset(int sample_count, int sample) {
    return raster_detail::sample_offset(sample_count, sample);
}

TraceSurface geometry_surface(TraceSurface surface) {
    if (surface == TraceSurface::Atmosphere) return TraceSurface::Background;
    return surface == TraceSurface::Cloud ? TraceSurface::Body : surface;
}

using Vec3 = VisualVector;
struct Color { double r, g, b; };
struct Vertex { Vec3 position, normal; double u, v; };
struct ScreenVertex { double x, y, depth, u, v; Vec3 normal, position; };
struct Sample {
    Color color;
    double depth = std::numeric_limits<double>::infinity();
    int body = -1;
    Vec2 surface_uv{-1.0, -1.0};
    TraceSurface surface = TraceSurface::Background;
};
struct CloudBase {
    float r = 0.0f, g = 0.0f, b = 0.0f;
    std::uint32_t layer = 0;
};

Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Vec3 operator*(Vec3 a, double scale) { return {a.x * scale, a.y * scale, a.z * scale}; }
Vec3 cross(Vec3 a, Vec3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
double dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec3 normalize(Vec3 value) {
    const double length = std::sqrt(dot(value, value));
    return length > 0.0 ? value * (1.0 / length) : Vec3{0.0, 0.0, 1.0};
}
Color mix(Color a, Color b, double fraction) {
    return {a.r + (b.r - a.r) * fraction, a.g + (b.g - a.g) * fraction,
            a.b + (b.b - a.b) * fraction};
}
Color scale(Color a, double amount) { return {a.r * amount, a.g * amount, a.b * amount}; }

Color warm_tint(BodyKind kind) {
    switch (kind) {
    case BodyKind::Sun: return {0.92, 0.35, 0.04};
    case BodyKind::Mercury: return {0.48, 0.38, 0.30};
    case BodyKind::Venus: return {0.78, 0.55, 0.24};
    case BodyKind::Earth: return {0.20, 0.62, 0.44};
    case BodyKind::Mars: return {0.78, 0.31, 0.12};
    case BodyKind::Jupiter: return {0.66, 0.37, 0.17};
    case BodyKind::Saturn: return {0.72, 0.55, 0.30};
    case BodyKind::Uranus: return {0.18, 0.67, 0.62};
    case BodyKind::Neptune: return {0.10, 0.34, 0.82};
    default: return {0.5, 0.5, 0.5};
    }
}

int hex_digit(char digit) {
    if (digit >= '0' && digit <= '9') return digit - '0';
    if (digit >= 'a' && digit <= 'f') return digit - 'a' + 10;
    return digit - 'A' + 10;
}

Color parse_color(const std::string& hex) {
    const auto channel = [&](int offset) {
        const double srgb = (hex_digit(hex[offset]) * 16 + hex_digit(hex[offset + 1])) / 255.0;
        return std::pow(srgb, 2.2);
    };
    return {channel(1), channel(3), channel(5)};
}

std::uint8_t to_byte(double linear) {
    return static_cast<std::uint8_t>(std::round(std::pow(std::clamp(linear, 0.0, 1.0), 1.0 / 2.2) * 255.0));
}

double smoothstep(double low, double high, double value) {
    const double t = std::clamp((value - low) / (high - low), 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

double hash(int x, int y, std::uint32_t seed) {
    std::uint32_t value = static_cast<std::uint32_t>(x) * 374761393u +
                          static_cast<std::uint32_t>(y) * 668265263u + seed * 2246822519u;
    value = (value ^ (value >> 13)) * 1274126177u;
    return static_cast<double>(value ^ (value >> 16)) / 4294967295.0;
}

double noise(double x, double y, std::uint32_t seed) {
    const int ix = static_cast<int>(std::floor(x));
    const int iy = static_cast<int>(std::floor(y));
    const double tx = smoothstep(0.0, 1.0, x - ix);
    const double ty = smoothstep(0.0, 1.0, y - iy);
    const double a = hash(ix, iy, seed) * (1.0 - tx) + hash(ix + 1, iy, seed) * tx;
    const double b = hash(ix, iy + 1, seed) * (1.0 - tx) + hash(ix + 1, iy + 1, seed) * tx;
    return a * (1.0 - ty) + b * ty;
}

struct Material {
    const Appearance& appearance;
    Color primary;
    Color secondary;
    bool emissive;
    BodyKind kind = BodyKind::Custom;
    const DesignOverrides* design = nullptr;
    const Texture* color_map = nullptr;
    const Texture* cloud_map = nullptr;
    const Texture* ring_map = nullptr;
    bool texture_filtering = false;
    double projected_radius=0;
    SphereMeshDetail mesh_detail;
    bool adaptive_geometry=false;
    bool cloud_pass = false;
    bool venus_surface_pass = false;
    bool venus_cloud_pass = false;
    double time = 0.0;
    const BodySpec* spec=nullptr;
    const OpticalBody* sun=nullptr;
    const std::vector<OpticalBody>* optical_bodies=nullptr;
    std::string id;
    double direct_light=1;
    bool photographic=false;
    bool shadows=true,high_frequency=true;
    TraceIllumination* illumination=nullptr;
    double emission_boost=1;
    Vec3 center{}, light{-0.4, 0.55, 0.75}, pole{0, 1, 0}, ring_normal{0, .89, -.46};
    double radius = 1.0, envelope = 1.0, cloud_radius = 1.018;
    const VisualDetailMap* detail = nullptr;
    std::vector<ImpactSurfacePatch> impact_patches;
};

SolarVisibility light_at(const Material& m,Vec3 world) {
    return m.shadows && m.sun && m.optical_bodies ? solar_visibility(world,*m.sun,*m.optical_bodies,m.id) : SolarVisibility{};
}

double irradiance(const Material& m,Vec3 world) {
    if(!m.photographic||!m.sun)return 1;
    const auto d=world-m.sun->center;
    return std::min(10000.0,1/std::max(1e-12,dot(d,d)));
}

TraceIllumination trace_illumination(const Material& m,Vec3 world,const SolarVisibility& visibility,
                                    double distance_term,double density=1) {
    TraceIllumination result;
    if(m.sun && m.id!=m.sun->id)result.light_source_id=m.sun->id;
    result.world_position={world.x,world.y,world.z};
    result.light_direction={m.light.x,m.light.y,m.light.z};
    result.irradiance=distance_term;result.body_eclipse_visibility=visibility.fraction;
    result.density_weight=density;result.occluders=visibility.occluders;
    return result;
}

struct ShaderFootprint {
    Vec2 dx{}, dy{};
    Vec3 world_dx{}, world_dy{};
};

double texture_lod(const Texture& texture, const ShaderFootprint& f) {
    const double rho = std::max(std::hypot(f.dx.x * texture.width, f.dx.y * texture.height),
                                std::hypot(f.dy.x * texture.width, f.dy.y * texture.height));
    return std::log2(std::max(1.0, rho));
}

ShaderFootprint mapped_footprint(const Material& m, double u, double v, const ShaderFootprint& f) {
    if (!m.design || (m.design->band_warp == 0 && m.design->storm_scale == 1 &&
        m.design->storm_aspect == 1 &&
        m.design->storm_longitude == (m.kind == BodyKind::Neptune ? .19 : .37) &&
        m.design->storm_latitude == (m.kind == BodyKind::Neptune ? .16 : .61))) return f;
    const auto axis = [&](Vec2 delta) {
        const auto a = solar_visual_uv(m.kind, u - delta.x * .5, v - delta.y * .5, *m.design);
        const auto b = solar_visual_uv(m.kind, u + delta.x * .5, v + delta.y * .5, *m.design);
        return Vec2{std::remainder(b.x - a.x, 1.0), b.y - a.y};
    };
    return {axis(f.dx), axis(f.dy), f.world_dx, f.world_dy};
}

Vec3 ring_normal_for(BodyKind kind, const DesignOverrides& design) {
    if (kind == BodyKind::Uranus) {
        const double tilt = (98.0 + design.axis_tilt_offset) * pi / 180.0;
        return {-std::sin(tilt) * std::cos(0.35), std::cos(tilt),
                 std::sin(tilt) * std::sin(0.35)};
    }
    const double tilt = std::atan2(0.46, 0.89) - design.ring_tilt_offset * pi / 180.0;
    return {0.0, std::cos(tilt), -std::sin(tilt)};
}

double shape_envelope(BodyKind kind, const DesignOverrides& d) {
    double sculpt = 0.0;
    for (float value : d.sculpt_visible) sculpt = std::max(sculpt, double(value));
    switch (kind) {
    case BodyKind::Sun: return 1 + .012 * d.relief + sculpt;
    case BodyKind::Mercury: return 1 + .026 * d.relief + sculpt;
    case BodyKind::Venus: return 1.055 + .006 * d.relief + sculpt;
    case BodyKind::Earth: return 1 + .012 * d.relief + sculpt;
    case BodyKind::Mars: return 1 + .0225 * d.relief + sculpt;
    case BodyKind::Jupiter: return 1 + .009 * d.relief + .006 * d.belt_relief + .008 * d.storm_relief + sculpt;
    case BodyKind::Saturn: return 1 + .013 * d.relief + sculpt;
    case BodyKind::Uranus: return 1 + .011 * d.relief + sculpt;
    case BodyKind::Neptune: return 1 + .015 * d.relief + .008 * d.storm_relief + sculpt;
    default: return 1;
    }
}

double ring_opacity(const Material& m, double radial, double footprint = 0) {
    if (radial < 0.0 || radial > 1.0) return 0.0;
    const double lod = std::max(m.high_frequency?0.0:3.0,std::log2(std::max(1.0, footprint * m.ring_map->width)));
    const auto at = [&](double r) {
        if (r < 0 || r > 1) return 0.0;
        const double gap = smoothstep(m.design->cassini_gap * .008,
                                      m.design->cassini_gap * .013 + .001, std::abs(r - .68));
        return sample_texture_alpha(*m.ring_map, r, .5, lod, false) * gap;
    };
    double alpha = at(radial);
    if (footprint > .0005) {
        alpha = (at(radial - footprint * .4) + at(radial - footprint * .2) + alpha +
                 at(radial + footprint * .2) + at(radial + footprint * .4)) / 5;
    }
    return alpha * std::clamp(m.design->ring_width, 0.0, 1.0);
}

double cloud_mask(const Material& m, double u, double v, double lod = 0) {
    if(!m.high_frequency)lod=std::max(3.0,lod);
    if(lod<=0) return sample_texture_rgb_mean(*m.cloud_map,u+m.design->cloud_motion*m.time*.006,v);
    const auto cloud = sample_texture_filtered(*m.cloud_map, u + m.design->cloud_motion * m.time * .006, v, lod);
    return (cloud[0] + cloud[1] + cloud[2]) / 3.0;
}

double cloud_transmission(const Material& m, Vec3 world, double lod = 0) {
    if (!m.shadows || !m.cloud_map || m.design->cloud_opacity == 0 || m.design->cloud_shadow == 0) return 1.0;
    const Vec3 p = (world - m.center) * (1.0 / m.radius);
    const double b = dot(p, m.light);
    const double t = -b + std::sqrt(std::max(0.0, b * b + m.cloud_radius * m.cloud_radius - dot(p, p)));
    const Vec3 hit = normalize(p + m.light * t);
    const double spin = m.time * .45;
    Vec3 local{hit.x*std::cos(spin)-hit.z*std::sin(spin),hit.y,hit.x*std::sin(spin)+hit.z*std::cos(spin)};
    if(m.spec && m.spec->rotation_period!=0) {
        const auto h=inverse_rotate_body_direction(*m.spec,m.time,{hit.x,hit.y,hit.z});local={h.x,h.z,-h.y};
    }
    const double u=std::atan2(local.z,local.x)/(2*pi);
    const double v=std::acos(std::clamp(local.y,-1.0,1.0))/pi;
    const double mask = (cloud_mask(m, u, v, lod) * 2 + cloud_mask(m, u + .0015, v, lod) +
                         cloud_mask(m, u - .0015, v, lod)) * .25;
    const double transmitted=cloud_light_transmission(mask,m.design->cloud_opacity,dot(hit,m.light));
    return 1-m.design->cloud_shadow*(1-transmitted);
}

Vec3 detailed_normal(const Material& m, double u, double v, Vec2 source, Vec3 normal, Vec3 world) {
    if (!m.high_frequency || !m.detail || m.design->surface_detail == 0) return normal;
    Vec2 slope = sample_visual_detail(*m.detail, source.x, source.y);
    const auto& d = *m.design;
    if (m.kind == BodyKind::Jupiter || m.kind == BodyKind::Saturn ||
        m.kind == BodyKind::Uranus || m.kind == BodyKind::Neptune) {
        constexpr double h = 0.0002;
        const auto a = solar_visual_uv(m.kind, u - h, v, d), b = solar_visual_uv(m.kind, u + h, v, d);
        const auto c = solar_visual_uv(m.kind, u, v - h, d), e = solar_visual_uv(m.kind, u, v + h, d);
        slope = {(slope.x * std::remainder(b.x - a.x, 1.0) + slope.y * (b.y - a.y)) / (2 * h),
                 (slope.x * std::remainder(e.x - c.x, 1.0) + slope.y * (e.y - c.y)) / (2 * h)};
    }
    const Vec3 radial = normalize(world - m.center);
    const double latitude = std::sin(pi * v);
    const double fade = smoothstep(0.0, 0.15, latitude);
    double amplitude = m.kind == BodyKind::Earth ? .012 : m.kind == BodyKind::Mars ? .045 :
                       m.kind == BodyKind::Mercury ? .035 : .012;
    amplitude *= d.surface_detail * (m.venus_surface_pass ? d.radar_relief : d.relief) * fade;
    if(m.texture_filtering) amplitude*=smoothstep(20,40,m.projected_radius);
    const double du = std::clamp(slope.x * amplitude / (2 * pi * std::max(.12, latitude)), -.65, .65);
    const double dv = std::clamp(slope.y * amplitude / pi, -.65, .65);
    return perturb_visual_normal(normal, radial, m.pole, du, dv);
}

Color surface_color(const Material& material, double u, double v, Vec3 normal, Vec3 world, Vec3 view,
                     const ShaderFootprint& footprint = {}) {
    const auto& a = material.appearance;
    if (material.color_map) {
        const auto source = solar_visual_uv(material.kind, u, v, *material.design);
        const auto mapped = mapped_footprint(material, u, v, footprint);
        const auto texel = material.high_frequency
            ? sample_texture_anisotropic(*material.color_map,source.x,source.y,mapped.dx,mapped.dy)
            : sample_texture_filtered(*material.color_map,source.x,source.y,std::max(3.0,texture_lod(*material.color_map,mapped)));
        Color color{std::pow(texel[0], 2.2), std::pow(texel[1], 2.2),
                    std::pow(texel[2], 2.2)};
        const DesignOverrides& design = *material.design;
        if (material.kind == BodyKind::Sun) {
            const double luma = (color.r + color.g + color.b) / 3.0;
            color = mix({0.65, 0.30, 0.055}, color, design.granulation);
            const double grains = material.high_frequency?noise(u * 150.0 * design.granule_scale,
                                        v * 75.0 * design.granule_scale, 19u):.5;
            color = scale(color, 0.93 + 0.14 * grains);
            const double spot = 1.0 - smoothstep(0.10, 0.38, luma);
            color = scale(color, 1.0 - spot * (design.sunspot_strength - 1.0) * 0.25);
        }
        if (material.kind == BodyKind::Mercury) {
            color = mix({0.31, 0.30, 0.29}, color, design.band_contrast);
        }
        if (material.kind == BodyKind::Jupiter || material.kind == BodyKind::Saturn ||
            material.kind == BodyKind::Uranus || material.kind == BodyKind::Neptune) {
            color = mix({0.34, 0.32, 0.30}, color, design.band_contrast);
        }
        if (material.kind == BodyKind::Jupiter) {
            const double spot = solar_storm_mask(material.kind, source.x, source.y);
            const Color target = design.storm_scale < 1.0 ? Color{0.42, 0.35, 0.27} :
                                                            Color{0.67, 0.26, 0.095};
            color = mix(color, target,
                        std::clamp(std::abs(design.storm_scale - 1.0) * spot * 0.50, 0.0, 0.8));
        }
        if (material.kind == BodyKind::Neptune) {
            const double storm = solar_storm_mask(material.kind, source.x, source.y);
            const Color target = design.storm_scale < 1.0 ? Color{0.09, 0.16, 0.45} :
                                                            Color{0.025, 0.035, 0.16};
            color = mix(color, target,
                        std::clamp(std::abs(design.storm_scale - 1.0) * storm * 0.55, 0.0, 0.8));
        }
        if (design.color_shift > 0.0) {
            color = mix(color, warm_tint(material.kind), design.color_shift * 0.42);
        } else if (design.color_shift < 0.0) {
            color = mix(color, {0.18, 0.36, 0.72}, -design.color_shift * 0.42);
        }
        if (material.kind == BodyKind::Mars) {
            color = mix(color, {0.68, 0.30, 0.13}, design.dust_opacity * 0.78);
        }
        const double ice=material.kind==BodyKind::Earth?
            design.ice_extent*smoothstep(.72,.96,std::abs(.5-v)*2):0;
        if(ice>0) color=mix(color,{.82,.88,.91},ice);
        if (material.emissive) return scale(color, .94 + .06 * std::max(0.0, dot(normal, material.light)));
        const Vec3 detail_normal = detailed_normal(material, u, v, source, normal, world);
        const double unresolved = std::max(std::hypot(mapped.dx.x * 512, mapped.dx.y * 256),
                                           std::hypot(mapped.dy.x * 512, mapped.dy.y * 256));
        normal = normalize(normal + (detail_normal - normal) * (1 / std::max(1.0, unresolved * .5)));
        const double diffuse = std::max(0.0, dot(normal, material.light));
        double transmission = cloud_transmission(material, world,
            material.cloud_map ? texture_lod(*material.cloud_map, footprint) : 0);
        if(material.illumination) {
            material.illumination->cloud_transmission=transmission;
            material.illumination->cloud_transmission_used=material.cloud_map!=nullptr;
            material.illumination->ring_transmission_used=material.kind==BodyKind::Saturn && material.ring_map;
        }
        if (material.shadows && material.kind == BodyKind::Saturn && material.ring_map) {
            const double distance = ring_plane_radius((world - material.center) * (1.0 / material.radius),
                                                       material.light, material.ring_normal);
            if (distance >= 1.15 && distance <= 2.46) {
                const double a = ring_plane_radius((world + footprint.world_dx - material.center) * (1.0 / material.radius),
                                                    material.light, material.ring_normal);
                const double b = ring_plane_radius((world + footprint.world_dy - material.center) * (1.0 / material.radius),
                                                    material.light, material.ring_normal);
                const double width = std::min(.2, (std::abs(a - distance) + std::abs(b - distance)) / 1.25);
                const double ring_transmission = ring_light_transmission(
                    ring_opacity(material,(distance-1.18)/1.25,width),dot(material.ring_normal,material.light));
                transmission *= ring_transmission;
                if(material.illumination)material.illumination->ring_transmission=ring_transmission;
            }
        }
        const double ocean=material.kind==BodyKind::Earth?
            smoothstep(texel[0]*1.25,texel[0]*1.25+.12,texel[2])*
                (1-smoothstep(.18,.42,texel[1]))*(1-ice):0;
        const bool rocky=material.kind==BodyKind::Mercury || material.kind==BodyKind::Earth ||
            material.kind==BodyKind::Mars || material.venus_surface_pass ||
            (material.kind==BodyKind::Custom && material.color_map);
        double surface_diffuse=diffuse,surface_specular=0;
        if(rocky) {
            const auto response=rock_surface_reflectance(normal,material.light,view,
                design.surface_roughness,ocean,ice);
            surface_diffuse=response.diffuse;
            surface_specular=response.specular*transmission*material.direct_light;
        }
        Color lit = scale(color, .025 + .975 * surface_diffuse * transmission * material.direct_light);
        lit.r+=surface_specular*.92;lit.g+=surface_specular*.96;lit.b+=surface_specular;
        if (material.kind == BodyKind::Earth) {
            const Vec3 half = normalize(view + material.light);
            const double fresnel = .025 + .32 * std::pow(1 - std::max(0.0, dot(normal, view)), 5);
            const double specular = std::pow(std::max(0.0, dot(normal, half)), 100) * ocean * fresnel * 3 * transmission * material.direct_light;
            lit.r += specular * .92; lit.g += specular * .96; lit.b += specular;
        }
        return lit;
    }
    const double latitude = 0.5 - v;
    const double terrain = noise(u * 12.0 + 20.0, v * 12.0 + 20.0, a.seed);
    const double detail = material.high_frequency?noise(u * 27.0 + 50.0, v * 27.0 + 50.0, a.seed + 17u):.5;
    const double warp = (terrain - 0.5) * a.terrain * 2.3;
    const double bands = 0.5 + 0.5 * std::sin((latitude + warp) * a.bands * 2.0 * pi);
    Color color = mix(material.primary, material.secondary, smoothstep(0.25, 0.75, bands));
    color = mix(color, {0.72, 0.82, 0.8}, a.clouds * smoothstep(0.63, 0.84, detail));
    const Vec3 light = material.light;
    const double diffuse = std::max(0.0, dot(normal, light));
    return scale(color, material.emissive ? 0.92 + 0.08 * diffuse :
        (material.optical_bodies ? .025 : .22) + (material.optical_bodies ? .975 : .78)*diffuse*material.direct_light);
}

enum class FragmentBlend { Opaque, Alpha, Cloud };

struct Fragment {
    Color color{};
    double alpha = 1.0;
    FragmentBlend blend = FragmentBlend::Opaque;
    SolarVisibility sunlight;
    std::optional<TraceIllumination> illumination;
};

Color impact_surface_color(const Material& material,Color color,double u,double v) {
    if(material.impact_patches.empty()) return color;
    const auto response=sample_impact_surface(material.impact_patches,u,v);
    return {color.r*(1-response.darkening)+response.emission[0],
            color.g*(1-response.darkening)+response.emission[1],
            color.b*(1-response.darkening)+response.emission[2]};
}

Fragment shade_base(const Material& material, double u, double v, Vec3 normal, Vec3 world, Vec3 view, bool ring,
                         const ShaderFootprint& footprint = {}) {
    if (material.venus_cloud_pass) {
        Color color = impact_surface_color(material,surface_color(material,u,v,normal,world,view,footprint),u,v);
        const double rim = std::pow(1 - std::max(0.0, dot(normal, view)), 3) *
                           smoothstep(-.12, .25, dot(normal, material.light)) *
                           material.design->atmosphere_density * .18 * material.direct_light;
        // Venus's visible deck is its atmosphere; composite its opacity only once.
        color = mix(color, {.48, .35, .15}, std::clamp(rim, 0.0, .36));
        return {color, material.design->cloud_opacity, FragmentBlend::Cloud};
    }
    if (material.cloud_pass) {
        const double lod = texture_lod(*material.cloud_map, footprint);
        const double mask = cloud_mask(material, u, v, lod);
        const double du = cloud_mask(material, u + .0015, v, lod) - cloud_mask(material, u - .0015, v, lod);
        const double dv = cloud_mask(material, u, v + .003, lod) - cloud_mask(material, u, v - .003, lod);
        // Convert existing mask differences into spherical slopes, fading at the poles.
        const double latitude=std::sin(pi*v),fade=smoothstep(0,.15,latitude);
        const double longitude_slope=std::clamp(du/.003*.008/(2*pi*std::max(.12,latitude)),-.4,.4)*fade;
        const double latitude_slope=std::clamp(dv/.006*.008/pi,-.4,.4)*fade;
        const Vec3 cloud_normal=material.high_frequency?
            perturb_visual_normal(normal,normal,material.pole,longitude_slope,latitude_slope):normal;
        const auto reflected=cloud_reflectance(mask,material.design->cloud_opacity,
            dot(normal,material.light),dot(cloud_normal,material.light),dot(normal,view),dot(material.light,view));
        return {scale({.93,.96,1.0},(.025+(reflected.brightness-.025)*material.direct_light)),reflected.alpha<.005?0.0:reflected.alpha,FragmentBlend::Cloud};
    }
    if (ring && material.ring_map) {
        const auto texel = sample_texture_filtered(*material.ring_map, u, v,
            std::max(material.high_frequency?0.0:3.0,texture_lod(*material.ring_map, footprint)), false);
        const double alpha = ring_opacity(material, u, std::abs(footprint.dx.x) + std::abs(footprint.dy.x));
        const Vec3 relative = (world - material.center) * (1.0 / material.radius);
        const double width = (std::sqrt(dot(footprint.world_dx, footprint.world_dx)) +
                               std::sqrt(dot(footprint.world_dy, footprint.world_dy))) / material.radius;
        const double visibility = material.shadows?planet_light_visibility(relative, material.light, 1.0, width):1;
        if(material.illumination) {
            material.illumination->self_shadow_visibility=visibility;
            material.illumination->self_shadow_used=true;
        }
        const double reflected=ring_reflectance(alpha,dot(normal,material.light),dot(normal,view),visibility);
        const double light=.025+(reflected-.025)*material.direct_light;
        return {scale({std::pow(texel[0], 2.2), std::pow(texel[1], 2.2),
                 std::pow(texel[2], 2.2)}, light), alpha < 0.03 ? 0.0 : alpha,
                FragmentBlend::Alpha};
    }
    if (ring && material.kind == BodyKind::Uranus) {
        const double alpha = material.design->ring_width *
                             (0.14 + 0.06 * std::sin(u * 8.0 * pi));
        return {{0.14, 0.32, 0.36}, alpha < 0.01 ? 0.0 : alpha, FragmentBlend::Alpha};
    }
    const double stripe = 0.5 + 0.5 * std::sin(u * 26.0 * pi);
    return {ring ? scale(mix(material.secondary, material.primary, stripe), 0.72)
                 : impact_surface_color(material,surface_color(material,u,v,normal,world,view,footprint),u,v), 1.0, FragmentBlend::Opaque};
}

Fragment shade_fragment(const Material& source,double u,double v,Vec3 normal,Vec3 world,Vec3 view,bool ring,
                          const ShaderFootprint& footprint={},bool record=false) {
    Material m=source;
    const auto visibility=light_at(m,world);
    const double distance_term=irradiance(m,world);
    m.direct_light=visibility.fraction*distance_term;
    std::optional<TraceIllumination> illumination;
    const bool consumes_light=!m.emissive && (!ring || m.ring_map || m.cloud_pass || m.venus_cloud_pass);
    if(record && consumes_light)illumination=trace_illumination(m,world,visibility,distance_term);
    m.illumination=illumination?&*illumination:nullptr;
    auto result=shade_base(m,u,v,normal,world,view,ring,footprint);
    if(m.emissive)result.color=scale(result.color,m.emission_boost);
    result.sunlight=visibility;result.illumination=std::move(illumination);return result;
}

struct InterpolatedPoint {
    double depth=0,u=0,v=0;
    Vec3 normal{},world{};
    bool valid=false;
};

struct TriangleDifferentials {
    std::array<double, 3> dx{}, dy{};
    explicit TriangleDifferentials(const std::array<ScreenVertex, 3>& vertices) {
        std::array<Vec2, 3> p{};
        for (int i = 0; i < 3; ++i) {
            const auto snap = [](double x) {
                return std::abs(x) < raster_detail::grid_aligned_min
                    ? std::round(x * raster_detail::subpixel_scale) / raster_detail::subpixel_scale : x;
            };
            p[i] = {snap(vertices[i].x), snap(vertices[i].y)};
        }
        const double area = (p[1].x - p[0].x) * (p[2].y - p[0].y) -
                            (p[2].x - p[0].x) * (p[1].y - p[0].y);
        if (!std::isfinite(area) || area == 0) return;
        for (int i = 0; i < 3; ++i) {
            dx[i] = (p[(i + 1) % 3].y - p[(i + 2) % 3].y) / area;
            dy[i] = (p[(i + 2) % 3].x - p[(i + 1) % 3].x) / area;
        }
    }
    ShaderFootprint at(const std::array<ScreenVertex, 3>& p, const InterpolatedPoint& q,
                        SamplingMode mode) const {
        const double scale = mode == SamplingMode::SSAA16 ? .25 : mode == SamplingMode::SSAA4 ? .5 : 1.0;
        const auto axis = [&](const std::array<double, 3>& d) {
            const auto derivative = [&](double a, double b, double c, double value) {
                return q.depth * (d[0] * (a - value) / p[0].depth +
                                   d[1] * (b - value) / p[1].depth +
                                   d[2] * (c - value) / p[2].depth) * scale;
            };
            return std::pair<Vec2, Vec3>{{derivative(p[0].u, p[1].u, p[2].u, q.u),
                                          derivative(p[0].v, p[1].v, p[2].v, q.v)},
                {derivative(p[0].position.x, p[1].position.x, p[2].position.x, q.world.x),
                 derivative(p[0].position.y, p[1].position.y, p[2].position.y, q.world.y),
                 derivative(p[0].position.z, p[1].position.z, p[2].position.z, q.world.z)}};
        };
        const auto x = axis(dx), y = axis(dy);
        return {x.first, y.first, x.second, y.second};
    }
};

// The receiving sample already has this exact perspective depth from its
// depth test. Reuse it without reassociating the attribute arithmetic.
InterpolatedPoint interpolate_point_at_depth(const std::array<ScreenVertex,3>& p,
                                             const std::array<double,3>& w,double depth) {
    InterpolatedPoint out;
    out.depth=depth;
    const auto interpolate=[&](double a,double b,double c) {
        return (w[0]*a/p[0].depth+w[1]*b/p[1].depth+w[2]*c/p[2].depth)*out.depth;
    };
    out.u=interpolate(p[0].u,p[1].u,p[2].u);out.v=interpolate(p[0].v,p[1].v,p[2].v);
    const Vec3 normal{interpolate(p[0].normal.x,p[1].normal.x,p[2].normal.x),
                      interpolate(p[0].normal.y,p[1].normal.y,p[2].normal.y),
                      interpolate(p[0].normal.z,p[1].normal.z,p[2].normal.z)};
    out.world={interpolate(p[0].position.x,p[1].position.x,p[2].position.x),
               interpolate(p[0].position.y,p[1].position.y,p[2].position.y),
               interpolate(p[0].position.z,p[1].position.z,p[2].position.z)};
    const auto finite=[](Vec3 v){return std::isfinite(v.x)&&std::isfinite(v.y)&&std::isfinite(v.z);};
    out.valid=std::isfinite(out.depth)&&std::isfinite(out.u)&&std::isfinite(out.v)&&
              finite(normal)&&dot(normal,normal)>0&&std::isfinite(dot(normal,normal))&&finite(out.world);
    out.normal=normalize(normal);
    return out;
}

InterpolatedPoint interpolate_point(const std::array<ScreenVertex,3>& p,const std::array<double,3>& w) {
    const double inverse=w[0]/p[0].depth+w[1]/p[1].depth+w[2]/p[2].depth;
    if(!std::isfinite(inverse) || inverse<=0) return {};
    return interpolate_point_at_depth(p,w,1/inverse);
}

struct MsaaPoint {
    Vec2 position{};
    InterpolatedPoint attributes;
    TraceShadingLocation location=TraceShadingLocation::PixelCenter;
    TracePointIssue center_issue=TracePointIssue::None,centroid_issue=TracePointIssue::None;
};
using MsaaWeights=std::array<std::array<double,3>,4>;

// This selector deliberately has no depth buffer or depth-passed mask input.
// Averaging affine SCREEN weights evaluates the geometric mean point without
// snapping a rational centroid back to the integer coverage grid.
std::pair<Vec2,std::array<double,3>> coverage_centroid(unsigned mask,const MsaaWeights& weights) {
    Vec2 position{};std::array<double,3> w{};int count=0;
    for(int s=0;s<4;++s) if(mask&(1u<<s)) {
        const auto offset=sample_offset(4,s);position.x+=offset.x;position.y+=offset.y;
        for(int k=0;k<3;++k) w[k]+=weights[s][k];
        ++count;
    }
    if(count) {position.x/=count;position.y/=count;for(auto& value:w) value/=count;}
    return {position,w};
}

bool choose_msaa_point(const raster_detail::TriangleCoverage& coverage,const std::array<ScreenVertex,3>& p,
                       Vec3 camera,bool cloud,int x,int y,unsigned mask,const MsaaWeights& weights,MsaaPoint& out) {
    if(!mask) return false;
    const auto evaluate=[&](const std::array<double,3>& w,InterpolatedPoint& attributes) {
        for(double v:w) if(!std::isfinite(v)||v<0) return TracePointIssue::InvalidInterpolation;
        attributes=interpolate_point(p,w);
        if(!attributes.valid) return TracePointIssue::InvalidInterpolation;
        if(cloud && dot(attributes.normal,camera-attributes.world)<=0) return TracePointIssue::BackFacing;
        return TracePointIssue::None;
    };
    constexpr auto scale=raster_detail::subpixel_scale;
    std::array<double,3> center{};
    out.position={.5,.5};out.location=TraceShadingLocation::PixelCenter;
    // The four covered sample positions surround the center. Convexity proves
    // center ownership, and their affine weights average to center weights.
    // Avoid an extra arbitrary-precision edge query for large full-coverage faces.
    bool center_covered=mask==15;
    if(center_covered) {
        for(int s=0;s<4;++s) for(int k=0;k<3;++k) center[k]+=weights[s][k]*.25;
    } else center_covered=coverage.weights(std::int64_t(x)*scale+scale/2,std::int64_t(y)*scale+scale/2,center);
    out.center_issue=center_covered
        ? evaluate(center,out.attributes) : TracePointIssue::OutsideCoverage;
    if(out.center_issue==TracePointIssue::None) return true;
    const auto centroid=coverage_centroid(mask,weights);
    out.position=centroid.first;out.location=TraceShadingLocation::CoverageCentroid;
    out.centroid_issue=evaluate(centroid.second,out.attributes);
    if(out.centroid_issue==TracePointIssue::None) return true;
    // Distances tie for the current 2x2 layout; canonical sample order breaks
    // ties. Keep the explicit distance comparison if the layout later changes.
    double closest=std::numeric_limits<double>::infinity();bool found=false;
    for(int s=0;s<4;++s) if(mask&(1u<<s)) {
        InterpolatedPoint candidate;
        if(evaluate(weights[s],candidate)!=TracePointIssue::None) continue;
        const auto position=sample_offset(4,s);
        const double distance=(position.x-.5)*(position.x-.5)+(position.y-.5)*(position.y-.5);
        if(distance<closest) {
            closest=distance;found=true;out.position=position;out.attributes=candidate;
            out.location=TraceShadingLocation::CoveredSample;
        }
    }
    return found;
}

// One exact sky image per rendering thread. Translation and simulation time do
// not change distant star directions; rotation, roll and viewport size do.
const std::vector<Color>& background_pixels(const RenderConfig& config, Vec3 view, Vec3 right, Vec3 up,
                                           double image_scale) {
    struct Cache {
        int width = -1, height = -1;
        bool celestial = false;
        std::array<double,3> orientation{};
        std::vector<Color> pixels;
    };
    static thread_local Cache cache;
    const std::array<double,3> orientation = config.celestial_sky
        ? std::array<double,3>{config.camera.yaw, config.camera.pitch, config.camera.roll}
        : std::array<double,3>{};
    if (cache.width == config.width && cache.height == config.height &&
        cache.celestial == config.celestial_sky && cache.orientation == orientation) return cache.pixels;
    cache.pixels.resize(static_cast<std::size_t>(config.width) * config.height);
    for (int y = 0; y < config.height; ++y) for (int x = 0; x < config.width; ++x) {
        const double vx = (x + 0.5 - config.width * 0.5) / config.width;
        const double vy = (y + 0.5 - config.height * 0.5) / config.height;
        const double vignette = 1.0 - 0.38 * std::min(1.0, vx * vx + vy * vy);
        Color background = scale({0.0036, 0.0054, 0.008}, vignette);
        if (hash(x, y, 97u) > 0.99988) background = {0.26, 0.29, 0.34};
        if (config.celestial_sky) {
            const auto direction = normalize(view*-1 + right*((x+.5-config.width*.5)/image_scale) +
                                             up*((config.height*.5-y-.5)/image_scale));
            const auto sky = directional_sky(direction, 1/image_scale);
            background = {sky[0],sky[1],sky[2]};
        }
        cache.pixels[static_cast<std::size_t>(y)*config.width+x] = background;
    }
    cache.width = config.width; cache.height = config.height;
    cache.celestial = config.celestial_sky; cache.orientation = orientation;
    return cache.pixels;
}

class Rasterizer {
public:
    Rasterizer(const Project& project, const RenderConfig& config)
        : config_(config), sample_count_(sampling_count(config.sampling)),
          owned_samples_(static_cast<std::size_t>(config.width) * config.height * sample_count_),
          samples_(owned_samples_), cloud_bases_(owned_cloud_bases_) {
        tile_x1_=config.width-1;tile_y1_=config.height-1;
        worker_count_=config.workers==0 ? std::min(8u,std::max(1u,std::thread::hardware_concurrency())) : config.workers;
        if(config.workers==0 && config.width*config.height<16384)worker_count_=1;
        deferred_=worker_count_>1;
        bins_.resize(((config.width+tile_size-1)/tile_size)*((config.height+tile_size-1)/tile_size));
        astronomical_ = project.duration_days > 0;
        const double yaw = config.camera.yaw, pitch = config.camera.pitch;
        view_direction_ = {std::sin(yaw) * std::cos(pitch), std::sin(pitch),
                           std::cos(yaw) * std::cos(pitch)};
        right_ = {std::cos(yaw), 0.0, -std::sin(yaw)};
        up_ = {-std::sin(yaw) * std::sin(pitch), std::cos(pitch),
               -std::cos(yaw) * std::sin(pitch)};
        const auto right=right_,up=up_;
        right_=right*std::cos(config.camera.roll)+up*std::sin(config.camera.roll);
        up_=up*std::cos(config.camera.roll)-right*std::sin(config.camera.roll);
        distance_ = project.view_extent * 1.35 / half_fov_tangent * config.camera.zoom;
        camera_position_ = Vec3{config.camera.target.x, config.camera.target.y, config.camera.target.z} +
                           view_direction_ * distance_;
        image_scale_ = config.height / (2.0 * half_fov_tangent);
        const auto& background = background_pixels(config, view_direction_, right_, up_, image_scale_);
        for (std::size_t pixel = 0; pixel < background.size(); ++pixel)
            for (int sample = 0; sample < sample_count_; ++sample)
                samples_[pixel * sample_count_ + sample].color = background[pixel];
        if (config_.trace_process && config_.trace_x >= 0) {
            const auto pixel = static_cast<std::size_t>(config_.trace_y) * config_.width + config_.trace_x;
            for (int s = 0; s < sample_count_; ++s)
                initial_samples_.push_back(snapshot_sample(samples_[pixel * sample_count_ + s], s));
        }
    }

    // Each tile owns disjoint samples. Commands within a tile retain submission
    // order, including transparent layers; trace storage and counters are local.
    void execute() {
        if(!deferred_)return;
        std::atomic<std::size_t> next{0};
        std::mutex merge;
        std::exception_ptr failure;
        const auto run=[&] {
            try {
                Rasterizer worker(*this);
                for(;;) {
                    const auto index=next.fetch_add(1);
                    if(index>=bins_.size())break;
                    const int columns=(config_.width+tile_size-1)/tile_size;
                    worker.tile_x0_=int(index%columns)*tile_size;
                    worker.tile_y0_=int(index/columns)*tile_size;
                    worker.tile_x1_=std::min(config_.width-1,worker.tile_x0_+tile_size-1);
                    worker.tile_y1_=std::min(config_.height-1,worker.tile_y0_+tile_size-1);
                    for(const auto command:bins_[index])commands_[command](worker);
                }
                std::lock_guard<std::mutex> lock(merge);
                shade_evaluations_+=worker.shade_evaluations_;
                if(!worker.events_.empty())events_=std::move(worker.events_);
                process_truncated_=process_truncated_||worker.process_truncated_;
            }catch(...) {std::lock_guard<std::mutex> lock(merge);if(!failure)failure=std::current_exception();}
        };
        std::vector<std::thread> threads;
        try {for(int i=1;i<worker_count_;++i)threads.emplace_back(run);}
        catch(...) {for(auto& t:threads)t.join();throw;}
        run();for(auto& t:threads)t.join();
        if(failure)std::rethrow_exception(failure);
    }

    double camera_depth(Vec3 world) const {
        const Vec3 relative = world - Vec3{config_.camera.target.x, config_.camera.target.y, config_.camera.target.z};
        return distance_ - dot(relative, view_direction_);
    }

    int mesh_rows(Vec3 center, double radius) const {
        if (!config_.preview_mesh) return 48;
        const double pixels = image_scale_ * radius / std::max(config_.near_clip, camera_depth(center)-radius);
        return pixels < 12 ? 12 : pixels < 110 ? 24 : 48;
    }

    bool visible_sphere(Vec3 center, double radius) const {
        const double depth = camera_depth(center);
        if (depth + radius < config_.near_clip) return false;
        const Vec3 relative=center-Vec3{config_.camera.target.x,config_.camera.target.y,config_.camera.target.z};
        const double horizontal=half_fov_tangent*config_.width/config_.height;
        return std::abs(dot(relative,right_))-depth*horizontal <= radius*std::sqrt(1+horizontal*horizontal) &&
               std::abs(dot(relative,up_))-depth*half_fov_tangent <= radius*std::sqrt(1+half_fov_tangent*half_fov_tangent);
    }

    bool project(Vec3 world, ScreenVertex& screen) const {
        const Vec3 relative = world - Vec3{config_.camera.target.x, config_.camera.target.y, config_.camera.target.z};
        const double depth = camera_depth(world);
        if (depth < config_.near_clip - 1e-9 || !std::isfinite(depth)) return false;
        const double projected_depth = std::max(depth, config_.near_clip);
        screen.x = config_.width * 0.5 + dot(relative, right_) * image_scale_ / projected_depth;
        screen.y = config_.height * 0.5 - dot(relative, up_) * image_scale_ / projected_depth;
        screen.depth = projected_depth;
        return std::isfinite(screen.x) && std::isfinite(screen.y);
    }

    void begin_cloud_layer() {
        if (cloud_bases_.empty()) cloud_bases_.resize(samples_.size());
        ++cloud_layer_;
    }

    void triangle(const std::array<Vertex, 3>& vertices, const Material& material,
                  int body_index, bool ring) {
        const auto triangle_id = next_triangle_id_++;
        std::array<double, 3> depths{};
        int inside_count = 0;
        for (int i = 0; i < 3; ++i) {
            depths[i] = camera_depth(vertices[i].position);
            if (!std::isfinite(depths[i])) return;
            inside_count += depths[i] >= config_.near_clip;
        }
        if (inside_count == 0) return;
        if (inside_count == 3) {
            rasterize_triangle(vertices, material, body_index, ring, triangle_id, 0);
            return;
        }
        std::array<Vertex, 4> clipped{};
        int count = 0;
        for (int i = 0; i < 3; ++i) {
            const int previous = (i + 2) % 3;
            const bool current_inside = depths[i] >= config_.near_clip;
            const bool previous_inside = depths[previous] >= config_.near_clip;
            if (current_inside != previous_inside) {
                // Always interpolate outside -> inside. Reversed shared edges
                // now produce bit-identical positions before screen snapping.
                const int outside = current_inside ? previous : i;
                const int inside = current_inside ? i : previous;
                const double t = std::clamp((config_.near_clip - depths[outside]) /
                                                (depths[inside] - depths[outside]), 0.0, 1.0);
                const Vertex& a = vertices[outside];
                const Vertex& b = vertices[inside];
                clipped[count++] = {a.position + (b.position - a.position) * t,
                                    a.normal + (b.normal - a.normal) * t,
                                    a.u + (b.u - a.u) * t,
                                    a.v + (b.v - a.v) * t};
            }
            if (current_inside) clipped[count++] = vertices[i];
        }
        for (int i = 1; i + 1 < count; ++i) {
            rasterize_triangle({clipped[0], clipped[i], clipped[i + 1]},
                               material, body_index, ring, triangle_id, i - 1);
        }
    }

private:
    static std::array<double, 3> rgb(Color c) { return {c.r, c.g, c.b}; }

    TraceSample snapshot_sample(const Sample& sample, int s) const {
        return {sample_offset(sample_count_, s), sample.body, sample.depth,
                rgb(sample.color), sample.surface};
    }

    // Called only after geometric coverage succeeds. Allocate nothing for other
    // pixels or for timing renders. Each event snapshots all samples before its
    // first write so uncovered/depth-rejected samples remain explainable too.
    TraceSampleStep* record_coverage(TraceEvent*& event, int x, int y, int s,
                                    TracePrimitive primitive, std::uint64_t id,
                                    int body, TraceSurface surface, int part = 0) {
        if (!config_.trace_process || x != config_.trace_x || y != config_.trace_y) return nullptr;
        if (!event) {
            if (events_.size() >= PixelTrace::max_events) {
                process_truncated_ = true;
                return nullptr;
            }
            events_.emplace_back();
            event = &events_.back();
            event->primitive = primitive;
            event->primitive_id = id;
            event->clipped_part = part;
            event->body_index = body;
            event->surface = surface;
            event->samples.resize(sample_count_);
            const auto pixel = static_cast<std::size_t>(y) * config_.width + x;
            for (int n = 0; n < sample_count_; ++n) {
                auto& step = event->samples[n];
                step.before = step.after = snapshot_sample(samples_[pixel * sample_count_ + n], n);
                step.blend_base_rgb = step.before.linear_rgb;
            }
        }
        auto& step = event->samples[s];
        step.covered = true;
        return &step;
    }

    static void record_depth(TraceSampleStep* step, double depth, double previous) {
        if (!step) return;
        step->candidate_depth = depth;
        step->depth_test = depth >= previous ? TraceDepthTest::Rejected : TraceDepthTest::Passed;
        if (step->depth_test == TraceDepthTest::Rejected) step->action = TraceAction::DepthRejected;
    }

    void rasterize_msaa_pixel(const raster_detail::TriangleCoverage& coverage,const std::array<ScreenVertex,3>& p,
                              const Material& material,int body_index,bool ring,std::uint64_t triangle_id,
                              int part,int x,int y, const TriangleDifferentials& differentials) {
        // Only covered entries are read. Defer the larger attribute storage
        // until at least one sample passes depth; most bounding-box pixels do not.
        MsaaWeights weights;
        std::array<double,4> depths;
        unsigned covered=0,depth_passed=0,receivers=0;
        TraceEvent* event=nullptr;
        const bool cloud=material.cloud_pass||material.venus_cloud_pass;
        const auto surface=ring?TraceSurface::Ring:cloud?TraceSurface::Cloud:TraceSurface::Body;
        const auto pixel=(static_cast<std::size_t>(y)*config_.width+x)*4;
        constexpr auto scale=raster_detail::subpixel_scale;
        for(int s=0;s<4;++s) {
            const auto offset=sample_offset(4,s);
            if(!coverage.weights(std::int64_t(x)*scale+std::int64_t(offset.x*scale),
                                 std::int64_t(y)*scale+std::int64_t(offset.y*scale),weights[s])) continue;
            covered|=1u<<s;
            auto* step=record_coverage(event,x,y,s,TracePrimitive::Triangle,triangle_id,body_index,surface,part);
            const auto& w=weights[s];
            const double depth=1/(w[0]/p[0].depth+w[1]/p[1].depth+w[2]/p[2].depth);
            if(!std::isfinite(depth)||depth<=0) {if(step) step->action=TraceAction::InvalidAttributes;continue;}
            depths[s]=depth;
            record_depth(step,depth,samples_[pixel+s].depth);
            if(depth>=samples_[pixel+s].depth) continue;
            depth_passed|=1u<<s;
        }
        if(!depth_passed) return;
        MsaaPoint point;
        const bool has_point=choose_msaa_point(coverage,p,camera_position_,cloud,x,y,covered,weights,point);
        std::array<InterpolatedPoint,4> attributes;
        for(int s=0;s<4;++s) if(depth_passed&(1u<<s)) {
            auto* step=event?&event->samples[s]:nullptr;
            auto& at=attributes[s];const auto offset=sample_offset(4,s);
            at.depth=depths[s];
            if(has_point && offset.x==point.position.x && offset.y==point.position.y) at=point.attributes;
            else if(cloud) at=interpolate_point_at_depth(p,weights[s],depths[s]);
            else {
                // Non-cloud sample writes need their own depth/UV, but normals
                // and world positions are needed only at the shared shader point.
                const auto& w=weights[s];
                at.u=(w[0]*p[0].u/p[0].depth+w[1]*p[1].u/p[1].depth+w[2]*p[2].u/p[2].depth)*at.depth;
                at.v=(w[0]*p[0].v/p[0].depth+w[1]*p[1].v/p[1].depth+w[2]*p[2].v/p[2].depth)*at.depth;
                at.valid=std::isfinite(at.u)&&std::isfinite(at.v);
            }
            if(!at.valid) {if(step) step->action=TraceAction::InvalidAttributes;continue;}
            if(cloud && dot(at.normal,camera_position_-at.world)<=0) {
                if(step) step->action=TraceAction::BackfaceRejected;
                continue;
            }
            receivers|=1u<<s;
        }
        if(!receivers) return;
        if(!has_point) {
            if(event) {
                event->shading_failure=TracePointIssue::NoValidCoveredPoint;
                for(int s=0;s<4;++s) if(receivers&(1u<<s)) event->samples[s].action=TraceAction::InvalidAttributes;
            }
            return;
        }
        const auto& at=point.attributes;
        const auto fragment=shade_fragment(material,at.u,at.v,at.normal,at.world,
                                           normalize(camera_position_-at.world),ring,
                                           config_.filter_shading && config_.texture_filtering ? differentials.at(p, at, config_.sampling) : ShaderFootprint{},event!=nullptr);
        ++shade_evaluations_;
        if(event) event->shading.push_back({point.position,rgb(fragment.color),fragment.alpha,
                                           point.location,point.center_issue,point.centroid_issue});
        if(event) {event->shading.back().solar_visibility=fragment.sunlight.fraction;event->shading.back().occluders=fragment.sunlight.occluders;}
        if(event && fragment.illumination)event->shading.back().illumination.push_back(*fragment.illumination);
        for(int s=0;s<4;++s) if(receivers&(1u<<s)) {
            auto& sample=samples_[pixel+s];auto* step=event?&event->samples[s]:nullptr;
            if(step) {
                step->shading_index=0;step->source_rgb=rgb(fragment.color);step->alpha=fragment.alpha;
                step->blend=fragment.blend==FragmentBlend::Cloud?TraceBlend::CloudBase:
                    fragment.blend==FragmentBlend::Alpha?TraceBlend::Alpha:TraceBlend::Replace;
            }
            if(fragment.alpha<=0) {if(step) step->action=TraceAction::Transparent;continue;}
            if(fragment.blend==FragmentBlend::Cloud) {
                blend_cloud(pixel+s,sample,fragment.color,fragment.alpha);
                if(step) {const auto& base=cloud_bases_[pixel+s];step->blend_base_rgb={base.r,base.g,base.b};}
            } else if(fragment.blend==FragmentBlend::Alpha) sample.color=mix(sample.color,fragment.color,fragment.alpha);
            else sample.color=fragment.color;
            sample.depth=attributes[s].depth;sample.body=body_index;
            sample.surface_uv=ring?Vec2{-1,-1}:Vec2{attributes[s].u,attributes[s].v};sample.surface=surface;
            if(step) {step->action=TraceAction::Written;step->after=snapshot_sample(sample,s);}
        }
    }

    void rasterize_triangle(const std::array<Vertex, 3>& vertices, const Material& material,
                            int body_index, bool ring, std::uint64_t triangle_id, int part) {
        std::array<ScreenVertex, 3> p{};
        for (int i = 0; i < 3; ++i) {
            if (!project(vertices[i].position, p[i])) return;
            p[i].normal = vertices[i].normal;
            p[i].position = vertices[i].position;
            p[i].u = vertices[i].u;
            p[i].v = vertices[i].v;
        }
        if(deferred_) {
            const raster_detail::TriangleCoverage c({{{p[0].x,p[0].y},{p[1].x,p[1].y},{p[2].x,p[2].y}}});
            if(!c.valid())return;
            const auto layer=cloud_layer_;
            enqueue(c.minimum().x,c.minimum().y,c.maximum().x,c.maximum().y,
                [p,material,body_index,ring,triangle_id,part,layer](Rasterizer& r) {
                    r.cloud_layer_=layer;r.rasterize_projected(p,material,body_index,ring,triangle_id,part);
                });
            return;
        }
        rasterize_projected(p,material,body_index,ring,triangle_id,part);
    }

    void rasterize_projected(const std::array<ScreenVertex,3>& p,const Material& material,
                            int body_index,bool ring,std::uint64_t triangle_id,int part) {
        const raster_detail::TriangleCoverage coverage({{{p[0].x,p[0].y},
                                                       {p[1].x,p[1].y}, {p[2].x,p[2].y}}});
        if (!coverage.valid()) return;
        const TriangleDifferentials differentials(p);
        const double left = coverage.minimum().x, right = coverage.maximum().x;
        const double top = coverage.minimum().y, bottom = coverage.maximum().y;
        if (right < 0.0 || bottom < 0.0 || left >= config_.width || top >= config_.height) return;
        const int min_x = static_cast<int>(std::floor(std::clamp(left, 0.0, double(config_.width - 1))));
        const int max_x = static_cast<int>(std::ceil(std::clamp(right, 0.0, double(config_.width - 1))));
        const int min_y = static_cast<int>(std::floor(std::clamp(top, 0.0, double(config_.height - 1))));
        const int max_y = static_cast<int>(std::ceil(std::clamp(bottom, 0.0, double(config_.height - 1))));
        for (int y = std::max(min_y,tile_y0_); y <= std::min(max_y,tile_y1_); ++y) {
            for (int x = std::max(min_x,tile_x0_); x <= std::min(max_x,tile_x1_); ++x) {
                if(config_.sampling==SamplingMode::MSAA4) {
                    rasterize_msaa_pixel(coverage,p,material,body_index,ring,triangle_id,part,x,y,differentials);
                    continue;
                }
                Fragment cached_fragment;
                bool cached = false;
                TraceEvent* event = nullptr;
                for (int s = 0; s < sample_count_; ++s) {
                    const Vec2 offset = sample_offset(sample_count_, s);
                    constexpr auto scale = raster_detail::subpixel_scale;
                    std::array<double, 3> weights;
                    if (!coverage.weights(std::int64_t(x)*scale + std::int64_t(offset.x*scale),
                                          std::int64_t(y)*scale + std::int64_t(offset.y*scale), weights)) continue;
                    const double w0 = weights[0], w1 = weights[1], w2 = weights[2];
                    auto* step = record_coverage(event, x, y, s, TracePrimitive::Triangle,
                        triangle_id, body_index, ring ? TraceSurface::Ring :
                        (material.cloud_pass || material.venus_cloud_pass)
                            ? TraceSurface::Cloud : TraceSurface::Body, part);
                    const double inverse_depth = w0 / p[0].depth + w1 / p[1].depth + w2 / p[2].depth;
                    const double depth = 1.0 / inverse_depth;
                    const std::size_t sample_index =
                        (static_cast<std::size_t>(y) * config_.width + x) * sample_count_ + s;
                    Sample& sample = samples_[sample_index];
                    record_depth(step, depth, sample.depth);
                    if (depth >= sample.depth) continue;
                    const auto interpolate = [&](double a, double b, double c) {
                        return (w0 * a / p[0].depth + w1 * b / p[1].depth +
                                w2 * c / p[2].depth) * depth;
                    };
                    const double u = interpolate(p[0].u, p[1].u, p[2].u);
                    const double v = interpolate(p[0].v, p[1].v, p[2].v);
                    const Vec3 normal = normalize({interpolate(p[0].normal.x, p[1].normal.x, p[2].normal.x),
                                                   interpolate(p[0].normal.y, p[1].normal.y, p[2].normal.y),
                                                   interpolate(p[0].normal.z, p[1].normal.z, p[2].normal.z)});
                    const Vec3 world{interpolate(p[0].position.x, p[1].position.x, p[2].position.x),
                                     interpolate(p[0].position.y, p[1].position.y, p[2].position.y),
                                     interpolate(p[0].position.z, p[1].position.z, p[2].position.z)};
                    if (material.cloud_pass || material.venus_cloud_pass) {
                        if (dot(normal, camera_position_ - world) <= 0.0) {
                            if (step) step->action = TraceAction::BackfaceRejected;
                            continue;
                        }
                    }
                    if (!cached || config_.sampling != SamplingMode::MSAA4) {
                        cached_fragment = shade_fragment(material, u, v, normal, world,
                                                          normalize(camera_position_ - world), ring,
                            config_.filter_shading && config_.texture_filtering ? differentials.at(p, {depth, u, v, normal, world, true},
                                                                     config_.sampling) : ShaderFootprint{},event!=nullptr);
                        ++shade_evaluations_;
                        cached = true;
                        if (event) event->shading.push_back({offset, rgb(cached_fragment.color),
                                                            cached_fragment.alpha});
                        if(event) {event->shading.back().solar_visibility=cached_fragment.sunlight.fraction;event->shading.back().occluders=cached_fragment.sunlight.occluders;}
                        if(event && cached_fragment.illumination)event->shading.back().illumination.push_back(*cached_fragment.illumination);
                    }
                    if (step) {
                        step->shading_index = static_cast<int>(event->shading.size()) - 1;
                        step->source_rgb = rgb(cached_fragment.color);
                        step->alpha = cached_fragment.alpha;
                        step->blend = cached_fragment.blend == FragmentBlend::Cloud ? TraceBlend::CloudBase :
                            cached_fragment.blend == FragmentBlend::Alpha ? TraceBlend::Alpha : TraceBlend::Replace;
                    }
                    if (cached_fragment.alpha <= 0.0) {
                        if (step) step->action = TraceAction::Transparent;
                        continue;
                    }
                    if (cached_fragment.blend == FragmentBlend::Cloud) {
                        blend_cloud(sample_index, sample, cached_fragment.color, cached_fragment.alpha);
                        if (step) {
                            const auto& base = cloud_bases_[sample_index];
                            step->blend_base_rgb = {base.r, base.g, base.b};
                        }
                    } else if (cached_fragment.blend == FragmentBlend::Alpha) {
                        sample.color = mix(sample.color, cached_fragment.color, cached_fragment.alpha);
                    } else {
                        sample.color = cached_fragment.color;
                    }
                    sample.depth = depth;
                    sample.body = body_index;
                    sample.surface_uv = ring ? Vec2{-1.0, -1.0} : Vec2{u, v};
                    sample.surface = ring ? TraceSurface::Ring :
                        (material.cloud_pass || material.venus_cloud_pass)
                            ? TraceSurface::Cloud : TraceSurface::Body;
                    if (step) {
                        step->action = TraceAction::Written;
                        step->after = snapshot_sample(sample, s);
                    }
                }
            }
        }
    }

public:
    void trail(const BodyTrail& trail, Color color, int body_index,
               TraceSurface surface = TraceSurface::Trail) {
        if(deferred_) {
            enqueue(0,0,config_.width-1,config_.height-1,
                [trail,color,body_index,surface](Rasterizer& r){r.trail(trail,color,body_index,surface);});
            return;
        }
        for (std::size_t segment = 1; segment < trail.points.size(); ++segment) {
            const double plane = (config_.true_scale || astronomical_) ? 0 : surface == TraceSurface::ReferenceTrail ? -0.07 : -0.05;
            Vec3 world_a{trail.points[segment - 1].x, trail.points[segment - 1].y, trail.points[segment - 1].z+plane};
            Vec3 world_b{trail.points[segment].x, trail.points[segment].y, trail.points[segment].z+plane};
            const double depth_a = camera_depth(world_a);
            const double depth_b = camera_depth(world_b);
            if (!std::isfinite(depth_a) || !std::isfinite(depth_b) ||
                (depth_a < config_.near_clip && depth_b < config_.near_clip)) continue;
            if ((depth_a < config_.near_clip) != (depth_b < config_.near_clip)) {
                const double t = std::clamp((config_.near_clip - depth_a) / (depth_b - depth_a),
                                            0.0, 1.0);
                const Vec3 intersection = world_a + (world_b - world_a) * t;
                if (depth_a < config_.near_clip) world_a = intersection;
                else world_b = intersection;
            }
            ScreenVertex a{}, b{};
            if (!project(world_a, a) || !project(world_b, b)) continue;
            const double dx = b.x - a.x, dy = b.y - a.y;
            double start = 0.0, end = 1.0;
            const auto clip = [&](double p, double q) {
                if (p == 0.0) return q >= 0.0;
                const double t = q / p;
                if (p < 0.0) start = std::max(start, t);
                else end = std::min(end, t);
                return start <= end;
            };
            if (!clip(-dx, a.x + 1.0) || !clip(dx, config_.width + 1.0 - a.x) ||
                !clip(-dy, a.y + 1.0) || !clip(dy, config_.height + 1.0 - a.y)) continue;

            const double x0 = a.x + dx * start, x1 = a.x + dx * end;
            const double y0 = a.y + dy * start, y1 = a.y + dy * end;
            const int min_x = static_cast<int>(std::floor(std::clamp(std::min(x0, x1) - 1.0,
                                                                      0.0, double(config_.width - 1))));
            const int max_x = static_cast<int>(std::ceil(std::clamp(std::max(x0, x1) + 1.0,
                                                                     0.0, double(config_.width - 1))));
            const int min_y = static_cast<int>(std::floor(std::clamp(std::min(y0, y1) - 1.0,
                                                                      0.0, double(config_.height - 1))));
            const int max_y = static_cast<int>(std::ceil(std::clamp(std::max(y0, y1) + 1.0,
                                                                     0.0, double(config_.height - 1))));
            const double length_squared = dx * dx + dy * dy;
            for (int y = std::max(min_y,tile_y0_); y <= std::min(max_y,tile_y1_); ++y) {
                for (int x = std::max(min_x,tile_x0_); x <= std::min(max_x,tile_x1_); ++x) {
                    const std::size_t pixel = static_cast<std::size_t>(y) * config_.width + x;
                    TraceEvent* event = nullptr;
                    for (int s = 0; s < sample_count_; ++s) {
                        const Vec2 offset = sample_offset(sample_count_, s);
                        const double sx = x + offset.x;
                        const double sy = y + offset.y;
                        const double t = length_squared > 0.0
                            ? std::clamp(((sx - a.x) * dx + (sy - a.y) * dy) / length_squared, start, end)
                            : start;
                        const double ox = sx - (a.x + dx * t), oy = sy - (a.y + dy * t);
                        if (ox * ox + oy * oy > 0.36) continue;
                        auto* step = record_coverage(event, x, y, s, TracePrimitive::TrailSegment,
                                                     segment, body_index, surface);
                        const double depth = 1.0 / ((1.0 - t) / a.depth + t / b.depth);
                        Sample& sample = samples_[pixel * sample_count_ + s];
                        record_depth(step, depth, sample.depth);
                        if (depth >= sample.depth) continue;
                        sample.color = mix(sample.color, color,
                                           surface == TraceSurface::ReferenceTrail ? 0.5 : 0.65);
                        sample.depth = depth;
                        sample.body = body_index;
                        sample.surface_uv = {-1.0, -1.0};
                        sample.surface = surface;
                        if (step) {
                            step->source_rgb = rgb(color);
                            step->alpha = surface == TraceSurface::ReferenceTrail ? 0.5 : 0.65;
                            step->blend = TraceBlend::Alpha;
                            step->action = TraceAction::Written;
                            step->after = snapshot_sample(sample, s);
                        }
                    }
                }
            }
        }
    }

    void atmosphere(const Material& m, int body_index) {
        if (!m.design || m.design->atmosphere_density <= 0 || m.kind == BodyKind::Mercury ||
            m.kind == BodyKind::Sun || m.kind == BodyKind::Custom || m.kind == BodyKind::Venus) return;
        const double scale_height = m.kind == BodyKind::Mars ? .004 : m.kind == BodyKind::Earth ? .008 : .006;
        const double outer = m.radius * (std::max(m.envelope,
            m.kind == BodyKind::Earth ? m.cloud_radius : m.envelope) + .018);
        ScreenVertex projected{};
        const double center_depth = camera_depth(m.center);
        if (center_depth + outer < config_.near_clip) return;
        int x0 = 0, y0 = 0, x1 = config_.width - 1, y1 = config_.height - 1;
        if (center_depth > outer + config_.near_clip && project(m.center, projected)) {
        const double size = image_scale_ * outer / (center_depth - outer);
            if (projected.x + size < 0 || projected.x - size >= config_.width ||
                projected.y + size < 0 || projected.y - size >= config_.height) return;
            x0 = int(std::clamp(std::floor(projected.x - size), 0.0, double(x1)));
            x1 = int(std::clamp(std::ceil(projected.x + size), 0.0, double(x1)));
            y0 = int(std::clamp(std::floor(projected.y - size), 0.0, double(y1)));
            y1 = int(std::clamp(std::ceil(projected.y + size), 0.0, double(y1)));
        }
        if(deferred_) {
            enqueue(x0,y0,x1,y1,[m,body_index](Rasterizer& r){r.atmosphere(m,body_index);});
            return;
        }
        x0=std::max(x0,tile_x0_);x1=std::min(x1,tile_x1_);
        y0=std::max(y0,tile_y0_);y1=std::min(y1,tile_y1_);
        const Vec3 offset = camera_position_ - m.center;
        const double c = dot(offset, offset) - outer * outer;
        const Color daylight = m.kind == BodyKind::Mars ? Color{.40, .19, .07} :
                               m.kind == BodyKind::Venus ? Color{.48, .35, .15} :
                               m.kind == BodyKind::Earth ? Color{.10, .32, .72} :
                               m.kind == BodyKind::Jupiter || m.kind == BodyKind::Saturn ? Color{.32, .28, .20} :
                               Color{.12, .30, .48};
        for (int y = y0; y <= y1; ++y) for (int x = x0; x <= x1; ++x) {
            double cached_alpha = 0.0; Color cached_color{}; bool cached = false;
            TraceEvent* event = nullptr;
            for (int s = 0; s < sample_count_; ++s) {
                const Vec2 sub = sample_offset(sample_count_, s);
                const Vec3 ray = normalize(view_direction_ * -1.0 +
                    right_ * ((x + sub.x - config_.width * .5) / image_scale_) +
                    up_ * ((config_.height * .5 - y - sub.y) / image_scale_));
                const double b = dot(offset, ray), discriminant = b * b - c;
                if (discriminant <= 0) continue;
                auto* trace_step = record_coverage(event, x, y, s, TracePrimitive::Atmosphere,
                    static_cast<std::uint64_t>(body_index), body_index, TraceSurface::Atmosphere);
                const double root = std::sqrt(discriminant);
                const double forward = -dot(ray, view_direction_);
                const double entry = std::max(config_.near_clip / forward, -b - root);
                Sample& sample = samples_[(static_cast<std::size_t>(y) * config_.width + x) * sample_count_ + s];
                const double exit = std::min(-b + root, sample.depth / forward);
                if (trace_step) { trace_step->ray_entry = entry; trace_step->ray_exit = exit; }
                if (exit <= entry) {
                    if (trace_step) trace_step->action = TraceAction::Occluded;
                    continue;
                }
                if (!cached || config_.sampling != SamplingMode::MSAA4) {
                    double column = 0, illumination = 0,visible=0;
                    std::vector<std::string> occluders;
                    std::vector<TraceIllumination> light_samples;
                    // Four short steps approximate a thin exponential scattering layer.
                    for (int step = 0; step < 4; ++step) {
                        const Vec3 p = offset + ray * (entry + (exit - entry) * (step + .5) / 4);
                        const double r = std::sqrt(dot(p, p));
                        const double altitude = std::max(0.0, r / m.radius - 1.0);
                        const double density = std::exp(-altitude / scale_height) *
                            smoothstep(0.0, m.radius * .004, outer - r);
                        column += density;
                        const Vec3 point=m.center+p;
                        const auto solar=light_at(m,point);
                        const double distance_term=irradiance(m,point);
                        visible+=density*solar.fraction;
                        if(event)for(const auto& id:solar.occluders)
                            if(std::find(occluders.begin(),occluders.end(),id)==occluders.end())occluders.push_back(id);
                        illumination += density * smoothstep(-.12, .25, dot(p * (1 / r), m.light))*solar.fraction*distance_term;
                        if(event)light_samples.push_back(trace_illumination(m,point,solar,distance_term,density));
                    }
                    const double sun = column > 0 ? illumination / column : 0;
                    const double phase = .75 * (1 + std::pow(dot(ray, m.light), 2));
                    const double depth = column * (exit - entry) / (4 * m.radius) * m.design->atmosphere_density *
                                         (m.kind == BodyKind::Venus ? m.design->cloud_opacity : 1.0);
                    cached_alpha = std::min(.32, 1 - std::exp(-depth * 1.6)) * sun;
                    cached_color = scale(daylight, .8 + .2 * phase);
                    ++shade_evaluations_; cached = true;
                    if (event) event->shading.push_back({sub, rgb(cached_color), cached_alpha});
                    if(event) {event->shading.back().solar_visibility=column>0?visible/column:1;event->shading.back().occluders=std::move(occluders);}
                    if(event)event->shading.back().illumination=std::move(light_samples);
                }
                if (trace_step) {
                    trace_step->shading_index = static_cast<int>(event->shading.size()) - 1;
                    trace_step->source_rgb = rgb(cached_color);
                    trace_step->alpha = cached_alpha;
                    trace_step->blend = TraceBlend::Alpha;
                }
                if (cached_alpha <= 0.00001) {
                    if (trace_step) trace_step->action = TraceAction::Transparent;
                    continue;
                }
                sample.color = mix(sample.color, cached_color, cached_alpha);
                // Scattering contributes color but cannot hide or select geometry.
                if (sample.surface == TraceSurface::Background) sample.surface = TraceSurface::Atmosphere;
                if (trace_step) {
                    trace_step->action = TraceAction::Written;
                    trace_step->after = snapshot_sample(sample, s);
                }
            }
        }
    }

    void impact(const ImpactSprite& sprite, std::uint64_t id) {
        const Vec3 center{sprite.x,sprite.y,sprite.z};
        ScreenVertex projected{};
        if(!project(center,projected)) return;
        const double size=image_scale_*sprite.radius/projected.depth;
        if(!std::isfinite(size) || size<=0 || projected.x+size<0 || projected.y+size<0 ||
           projected.x-size>=config_.width || projected.y-size>=config_.height) return;
        const int x0=static_cast<int>(std::clamp(std::floor(projected.x-size),0.0,double(config_.width-1)));
        const int x1=static_cast<int>(std::clamp(std::ceil(projected.x+size),0.0,double(config_.width-1)));
        const int y0=static_cast<int>(std::clamp(std::floor(projected.y-size),0.0,double(config_.height-1)));
        const int y1=static_cast<int>(std::clamp(std::ceil(projected.y+size),0.0,double(config_.height-1)));
        if(deferred_) {
            enqueue(x0,y0,x1,y1,[sprite,id](Rasterizer& r){r.impact(sprite,id);});
            return;
        }
        for(int y=std::max(y0,tile_y0_);y<=std::min(y1,tile_y1_);++y)
            for(int x=std::max(x0,tile_x0_);x<=std::min(x1,tile_x1_);++x) {
            TraceEvent* event=nullptr;
            bool cached=false; double opacity=0;
            for(int s=0;s<sample_count_;++s) {
                const auto offset=sample_offset(sample_count_,s);
                const double dx=(x+offset.x-projected.x)/size,dy=(y+offset.y-projected.y)/size;
                const double r2=dx*dx+dy*dy;
                if(r2>=1) continue;
                auto& sample=samples_[(static_cast<std::size_t>(y)*config_.width+x)*sample_count_+s];
                auto* step=record_coverage(event,x,y,s,TracePrimitive::Impact,id,sprite.body_index,TraceSurface::Impact);
                record_depth(step,projected.depth,sample.depth);
                if(projected.depth>=sample.depth) continue;
                if(config_.sampling!=SamplingMode::MSAA4 || !cached) {
                    opacity=std::clamp(sprite.opacity*std::exp(-r2*4)*(1-r2),0.0,1.0);
                    ++shade_evaluations_;cached=true;
                    if(event) event->shading.push_back({offset,sprite.color,opacity});
                }
                if(step) {
                    step->shading_index=static_cast<int>(event->shading.size())-1;
                    step->source_rgb=sprite.color;step->alpha=opacity;step->blend=TraceBlend::Alpha;
                }
                // Optical feedback changes color only; geometry depth, UV and selection stay intact.
                sample.color=mix(sample.color,{sprite.color[0],sprite.color[1],sprite.color[2]},opacity);
                if(step) {step->action=TraceAction::Written;step->after=snapshot_sample(sample,s);}
            }
        }
    }

    RenderFrame resolve() const {
        RenderFrame frame;
        frame.shade_evaluations = shade_evaluations_;
        frame.image = {config_.width, config_.height,
                       std::vector<std::uint8_t>(static_cast<std::size_t>(config_.width) * config_.height * 3)};
        frame.body_index.resize(static_cast<std::size_t>(config_.width) * config_.height, -1);
        frame.linear_rgb.resize(frame.body_index.size()*3);
        frame.depth.resize(frame.body_index.size(),std::numeric_limits<double>::infinity());
        frame.surface_uv.resize(frame.body_index.size(), {-1.0, -1.0});
        frame.surface_cloud.resize(frame.body_index.size(),0);
        frame.sample_surface_variation.resize(frame.body_index.size(), 0);
        for (std::size_t pixel = 0; pixel < frame.body_index.size(); ++pixel) {
            Color resolved{0.0, 0.0, 0.0};
            double nearest = std::numeric_limits<double>::infinity();
            const Sample& first = samples_[pixel * sample_count_];
            for (int s = 0; s < sample_count_; ++s) {
                const Sample& sample = samples_[pixel * sample_count_ + s];
                resolved = mix(resolved, sample.color, 1.0 / (s + 1));
                if (sample.body != first.body ||
                    geometry_surface(sample.surface) != geometry_surface(first.surface)) {
                    frame.sample_surface_variation[pixel] = 1;
                }
                if (sample.depth < nearest) {
                    nearest = sample.depth;
                    frame.body_index[pixel] = sample.body;
                    frame.surface_uv[pixel] = sample.surface_uv;
                    frame.surface_cloud[pixel] = sample.surface==TraceSurface::Cloud;
                }
            }
            frame.depth[pixel]=nearest;
            frame.linear_rgb[pixel*3]=float(resolved.r);frame.linear_rgb[pixel*3+1]=float(resolved.g);frame.linear_rgb[pixel*3+2]=float(resolved.b);
            const auto display=display_transform(rgb(resolved),config_.exposure_ev,config_.tone_mapping);
            for(int channel=0;channel<3;++channel)frame.image.rgb[pixel*3+channel]=to_byte(display[channel]);
        }
        return frame;
    }

    void trace_pixel(RenderFrame& frame) const {
        if (config_.trace_x >= 0 && config_.trace_y >= 0) {
            PixelTrace trace;
            trace.x = config_.trace_x;
            trace.y = config_.trace_y;
            trace.sampling = config_.sampling;
            trace.exposure_ev=config_.exposure_ev;trace.tone_mapping=config_.tone_mapping;
            trace.process_recorded = config_.trace_process;
            trace.process_truncated = process_truncated_;
            trace.initial_samples = initial_samples_;
            trace.events = events_;
            Color resolved{};
            const std::size_t pixel = static_cast<std::size_t>(trace.y) * config_.width + trace.x;
            for (int s = 0; s < sample_count_; ++s) {
                const Sample& sample = samples_[pixel * sample_count_ + s];
                resolved = mix(resolved, sample.color, 1.0 / (s + 1));
                trace.samples.push_back({sample_offset(sample_count_, s),
                                         sample.body, sample.depth,
                                         {sample.color.r, sample.color.g, sample.color.b},
                                         sample.surface});
            }
            trace.display_rgb = {frame.image.rgb[pixel * 3], frame.image.rgb[pixel * 3 + 1],
                                 frame.image.rgb[pixel * 3 + 2]};
            trace.resolved_linear_rgb = rgb(resolved);
            frame.trace = std::move(trace);
        }
    }

private:
    Rasterizer(Rasterizer& r) : config_(r.config_),sample_count_(r.sample_count_),
        samples_(r.samples_),cloud_bases_(r.cloud_bases_),view_direction_(r.view_direction_),
        right_(r.right_),up_(r.up_),camera_position_(r.camera_position_),distance_(r.distance_),image_scale_(r.image_scale_) {astronomical_=r.astronomical_;}

    void enqueue(double x0,double y0,double x1,double y1,std::function<void(Rasterizer&)> command) {
        if(x1<0||y1<0||x0>=config_.width||y0>=config_.height)return;
        const int a=int(std::clamp(std::floor(x0),0.0,double(config_.width-1)))/tile_size;
        const int b=int(std::clamp(std::floor(x1),0.0,double(config_.width-1)))/tile_size;
        const int c=int(std::clamp(std::floor(y0),0.0,double(config_.height-1)))/tile_size;
        const int d=int(std::clamp(std::floor(y1),0.0,double(config_.height-1)))/tile_size;
        const auto id=commands_.size();commands_.push_back(std::move(command));
        const int columns=(config_.width+tile_size-1)/tile_size;
        for(int y=c;y<=d;++y)for(int x=a;x<=b;++x)bins_[y*columns+x].push_back(id);
    }

    void blend_cloud(std::size_t index, Sample& sample, Color color, double alpha) {
        CloudBase& base = cloud_bases_[index];
        if (base.layer != cloud_layer_) {
            base = {static_cast<float>(sample.color.r), static_cast<float>(sample.color.g),
                    static_cast<float>(sample.color.b), cloud_layer_};
        }
        sample.color = mix({base.r, base.g, base.b}, color, alpha);
    }

    const RenderConfig& config_;
    int sample_count_;
    std::vector<Sample> owned_samples_;
    std::vector<CloudBase> owned_cloud_bases_;
    std::vector<Sample>& samples_;
    std::vector<CloudBase>& cloud_bases_;
    static constexpr int tile_size=32;
    int tile_x0_=0,tile_y0_=0,tile_x1_=0,tile_y1_=0,worker_count_=1;
    bool deferred_=false;
    std::vector<std::function<void(Rasterizer&)>> commands_;
    std::vector<std::vector<std::size_t>> bins_;
    std::uint32_t cloud_layer_ = 0;
    std::uint64_t shade_evaluations_ = 0;
    std::uint64_t next_triangle_id_ = 0;
    std::vector<TraceSample> initial_samples_;
    std::vector<TraceEvent> events_;
    bool process_truncated_ = false;
    Vec3 view_direction_{}, right_{}, up_{};
    Vec3 camera_position_{};
    bool astronomical_ = false;
    double distance_ = 0.0;
    double image_scale_ = 0.0;
};

void draw_sphere(Rasterizer& rasterizer, const BodyState& body, const Material& material,
                 int body_index, double scale_factor, double time) {
    const Vec3 center{body.position.x, body.position.y, body.position.z};
    const double radius = body.radius * scale_factor;
    if (!rasterizer.visible_sphere(center, radius * (material.cloud_pass ? material.cloud_radius : material.envelope))) return;
    const int latitude_steps = material.color_map ?
        (material.adaptive_geometry ? material.mesh_detail.latitude_steps : rasterizer.mesh_rows(center,radius)) : 16;
    const int longitude_steps = latitude_steps * 2;
    const double spin = time * 0.45 +
                        (material.kind == BodyKind::Custom && !material.color_map ? material.appearance.seed * 0.017 : 0.0);
    const double c = std::cos(spin), s = std::sin(spin);
    const double tilt = material.kind == BodyKind::Uranus
        ? (98.0 + material.design->axis_tilt_offset) * pi / 180.0 : 0.0;
    const double tilt_c = std::cos(tilt), tilt_s = std::sin(tilt);
    const auto transform = [&](Vec3 local) {
        if(material.spec && material.spec->rotation_period!=0) {
            const auto v=rotate_body_direction(*material.spec,time,{local.x,-local.z,local.y});return Vec3{v.x,v.y,v.z};
        }
        const Vec3 spun{local.x*c+local.z*s,local.y,-local.x*s+local.z*c};
        const Vec3 tipped{spun.x*tilt_c-spun.y*tilt_s,spun.x*tilt_s+spun.y*tilt_c,spun.z};
        return material.kind==BodyKind::Uranus
            ? Vec3{tipped.x*std::cos(.35)+tipped.z*std::sin(.35),tipped.y,
                   -tipped.x*std::sin(.35)+tipped.z*std::cos(.35)} : tipped;
    };
    if (material.color_map && material.kind!=BodyKind::Custom && !material.cloud_pass && !material.adaptive_geometry) {
        const auto mesh=solar_surface_mesh(material.kind,*material.design,
            material.venus_surface_pass?SolarShapeLayer::VenusRadar:SolarShapeLayer::Visible,latitude_steps);
        std::vector<Vertex> transformed(mesh->vertices.size());
        for(std::size_t at=0;at<mesh->vertices.size();++at) {
            const auto& v=mesh->vertices[at];
            transformed[at]={center+transform(v.position)*radius,transform(v.normal),v.u,v.v};
        }
        for(int y=0;y<latitude_steps;++y) for(int x=0;x<longitude_steps;++x) {
            const int a=y*(longitude_steps+1)+x,b=a+longitude_steps+1;
            rasterizer.triangle({transformed[a],transformed[b],transformed[b+1]},material,body_index,false);
            rasterizer.triangle({transformed[a],transformed[b+1],transformed[a+1]},material,body_index,false);
        }
        return;
    }
    std::vector<Vertex> grid((latitude_steps + 1) * (longitude_steps + 1));
    for (int row = 0; row <= latitude_steps; ++row) {
        const double theta = pi * row / latitude_steps;
        for (int col = 0; col <= longitude_steps; ++col) {
            const double phi = 2.0 * pi * col / longitude_steps;
            const Vec3 local{std::sin(theta) * std::cos(phi), std::cos(theta),
                             std::sin(theta) * std::sin(phi)};
            const Vec3 normal = transform(local);
            double relief = 1.0;
            if (material.color_map && material.kind!=BodyKind::Custom && !material.cloud_pass) {
                const auto layer=material.venus_surface_pass?SolarShapeLayer::VenusRadar:SolarShapeLayer::Visible;
                relief=mesh_shape_multiplier(material.kind,double(col)/longitude_steps,double(row)/latitude_steps,
                                              *material.design,layer,material.mesh_detail);
            }
            if (material.cloud_pass) {
                relief = material.cloud_radius;
            }
            grid[row * (longitude_steps + 1) + col] =
                {center + normal * (radius * relief), normal,
                 static_cast<double>(col) / longitude_steps,
                 static_cast<double>(row) / latitude_steps};
        }
    }
    if (material.color_map && !material.cloud_pass) {
        for (int row = 1; row < latitude_steps; ++row) {
            for (int col = 0; col <= longitude_steps; ++col) {
                const int left = col == 0 ? longitude_steps - 1 : col - 1;
                const int right = col == longitude_steps ? 1 : col + 1;
                const int at = row * (longitude_steps + 1) + col;
                const Vec3 along = grid[row * (longitude_steps + 1) + right].position -
                                   grid[row * (longitude_steps + 1) + left].position;
                const Vec3 down = grid[(row + 1) * (longitude_steps + 1) + col].position -
                                  grid[(row - 1) * (longitude_steps + 1) + col].position;
                grid[at].normal = normalize(cross(along, down));
            }
        }
    }
    for (int row = 0; row < latitude_steps; ++row) {
        for (int col = 0; col < longitude_steps; ++col) {
            const int first = row * (longitude_steps + 1) + col;
            const int second = first + longitude_steps + 1;
            rasterizer.triangle({grid[first], grid[second], grid[second + 1]}, material, body_index, false);
            rasterizer.triangle({grid[first], grid[second + 1], grid[first + 1]}, material, body_index, false);
        }
    }
}

void draw_ring(Rasterizer& rasterizer, const BodyState& body, const Material& material,
               int body_index, double scale_factor) {
    const double ring_width = material.ring_map || material.kind == BodyKind::Uranus
        ? material.design->ring_width : material.appearance.ring_width;
    if (ring_width <= 0.0) return;
    const int segments=material.adaptive_geometry?(material.projected_radius>160?144:
        material.projected_radius>40?96:48):72;
    const double radius = body.radius * scale_factor;
    const double inner = radius * (material.kind == BodyKind::Uranus ? 1.32 : 1.18);
    const double outer = inner + radius * (material.kind == BodyKind::Uranus ? 0.12 :
                                           material.ring_map ? 1.25 : ring_width);
    const Vec3 center{body.position.x, body.position.y, body.position.z};
    const auto vertex = [&](double angle, double distance, double radial) {
        if(material.spec && material.spec->rotation_period!=0) {
            const auto v=rotate_body_direction(*material.spec,material.time,{std::cos(angle)*distance,std::sin(angle)*distance,0});
            return Vertex{center+Vec3{v.x,v.y,v.z},material.ring_normal,radial,angle/(2*pi)};
        }
        if (material.kind == BodyKind::Uranus) {
            const double tilt = (98.0 + material.design->axis_tilt_offset) * pi / 180.0;
            const Vec3 local{std::cos(angle) * distance, 0.0,
                             std::sin(angle) * distance};
            const Vec3 tipped{local.x * std::cos(tilt), local.x * std::sin(tilt), local.z};
            return Vertex{center + Vec3{tipped.x * std::cos(0.35) + tipped.z * std::sin(0.35),
                                        tipped.y,
                                        -tipped.x * std::sin(0.35) + tipped.z * std::cos(0.35)},
                          material.ring_normal, radial, angle / (2.0 * pi)};
        }
        return Vertex{center + Vec3{std::cos(angle) * distance,
                                    std::sin(angle) * distance * -material.ring_normal.z,
                                    std::sin(angle) * distance * material.ring_normal.y},
                      material.ring_normal, radial, angle / (2.0 * pi)};
    };
    for (int segment = 0; segment < segments; ++segment) {
        const double a = 2.0 * pi * segment / segments;
        const double b = 2.0 * pi * (segment + 1) / segments;
        const Vertex ai = vertex(a, inner, 0.0), ao = vertex(a, outer, 1.0);
        const Vertex bi = vertex(b, inner, 0.0), bo = vertex(b, outer, 1.0);
        rasterizer.triangle({ai, ao, bo}, material, body_index, true);
        rasterizer.triangle({ai, bo, bi}, material, body_index, true);
    }
}

} // namespace

RenderFrame render_scene(const Project& project, const SceneSnapshot& snapshot,
                         const RenderConfig& config) {
    const auto start = std::chrono::steady_clock::now();
    validate_project(project);
    if (config.width <= 0 || config.height <= 0 || config.width > 8192 || config.height > 8192 ||
        config.workers<0 || config.workers>32 ||
        !std::isfinite(config.camera.yaw) || !std::isfinite(config.camera.pitch) || !std::isfinite(config.camera.roll) ||
        !std::isfinite(config.camera.zoom) || config.camera.zoom <= 0.0 ||
        !std::isfinite(config.camera.target.x) || !std::isfinite(config.camera.target.y) || !std::isfinite(config.camera.target.z) ||
        !std::isfinite(config.near_clip)||config.near_clip<=0||!std::isfinite(config.exposure_ev)||std::abs(config.exposure_ev)>20||
        !std::isfinite(config.bloom)||config.bloom<0||config.bloom>2||
        !std::isfinite(config.light_azimuth) || !std::isfinite(config.light_elevation) ||
        (config.sampling != SamplingMode::Single && config.sampling != SamplingMode::SSAA4 &&
         config.sampling != SamplingMode::MSAA4 && config.sampling != SamplingMode::SSAA16) ||
        ((config.trace_x != -1 || config.trace_y != -1) &&
         (config.trace_x < 0 || config.trace_x >= config.width ||
          config.trace_y < 0 || config.trace_y >= config.height))) {
        throw std::invalid_argument("Invalid render configuration");
    }
    const std::size_t sample_count = static_cast<std::size_t>(sampling_count(config.sampling));
    if (static_cast<std::size_t>(config.width) * config.height * sample_count > 8000000u ||
        !std::isfinite(project.view_extent * config.camera.zoom * 1.35 / half_fov_tangent)) {
        throw std::invalid_argument("Render size or camera distance is too large");
    }
    RenderConfig effective=config;
    if(config.workers==0) {
        const double distance=project.view_extent*1.35/half_fov_tangent*config.camera.zoom;
        double largest=0;
        const Vec3 view{std::sin(config.camera.yaw)*std::cos(config.camera.pitch),std::sin(config.camera.pitch),
                         std::cos(config.camera.yaw)*std::cos(config.camera.pitch)};
        for(const auto& body:snapshot.bodies) {
            const auto spec=std::find_if(project.bodies.begin(),project.bodies.end(),[&](const auto& b){return b.id==body.id;});
            if(spec==project.bodies.end())continue;
            const double radius=visible_body_radius(project,*spec,body.radius,config.true_scale);
            const double depth=distance-dot(Vec3{body.position.x-config.camera.target.x,body.position.y-config.camera.target.y,body.position.z-config.camera.target.z},view);
            if(depth+radius<config.near_clip)continue;
            largest=std::max(largest,config.height*radius/(2*half_fov_tangent*std::max(config.near_clip,depth-radius)));
        }
        if(largest<18)effective.workers=1; // tiny overview discs are geometry-bound
    }
    Rasterizer rasterizer(project, effective);
    std::vector<OpticalBody> optical_bodies;
    std::optional<OpticalBody> optical_sun;
    for(const auto& body:snapshot.bodies) {
        const auto spec=std::find_if(project.bodies.begin(),project.bodies.end(),[&](const auto& b){return b.id==body.id;});
        if(spec==project.bodies.end())continue;
        const double radius=visible_body_radius(project,*spec,body.radius,config.true_scale);
        OpticalBody optical{body.id,{body.position.x,body.position.y,body.position.z},radius};
        optical_bodies.push_back(optical);
        if(spec->kind==BodyKind::Sun||body.id=="sun")optical_sun=optical;
    }
    const auto configure = [&](Material& m, const BodyState& body, double scale_factor, bool detail) {
        m.center = {body.position.x, body.position.y, body.position.z};
        m.radius = body.radius * scale_factor;
        m.time = snapshot.time;
        const auto body_spec=std::find_if(project.bodies.begin(),project.bodies.end(),[&](const auto& v){return v.id==body.id;});
        if(body_spec!=project.bodies.end())m.spec=&*body_spec;
        m.id=body.id;m.photographic=config.photographic;m.emission_boost=project.units==SimulationUnits::Astronomical?8:1;
        m.shadows=config.shadows;m.high_frequency=config.high_frequency;
        m.sun=optical_sun ? &*optical_sun : nullptr;
        m.optical_bodies=config.eclipses ? &optical_bodies : nullptr;
        m.light = optical_sun && body.id!=optical_sun->id
            ? normalize(optical_sun->center-m.center)
            : normalize(Vec3{-.48, .62, .62});
        if(m.spec && m.spec->rotation_period!=0) {
            const auto pole=rotate_body_direction(*m.spec,m.time,{0,0,1});m.pole={pole.x,pole.y,pole.z};
        }
        if(config.preview_light && !optical_sun) m.light={
            std::sin(config.light_azimuth)*std::cos(config.light_elevation),
            std::sin(config.light_elevation),std::cos(config.light_azimuth)*std::cos(config.light_elevation)};
        if (!m.design) return;
        m.ring_normal = ring_normal_for(m.kind, *m.design);
        if(m.spec && m.spec->rotation_period!=0)m.ring_normal=m.pole;
        if (m.kind == BodyKind::Uranus) m.pole = m.ring_normal;
        m.envelope = shape_envelope(m.kind, *m.design);
        m.cloud_radius = m.envelope + m.design->cloud_altitude;
        if (m.kind == BodyKind::Earth) m.cloud_map = &solar_texture(m.kind, AssetLayer::Clouds);
        const double projected_radius = config.height * m.radius /
            (2 * half_fov_tangent * std::max(config.near_clip, rasterizer.camera_depth(m.center) - m.radius));
        m.projected_radius=projected_radius;
        m.adaptive_geometry=config.adaptive_geometry && !config.preview_mesh;
        if(m.adaptive_geometry) m.mesh_detail=sphere_mesh_detail(projected_radius);
        m.texture_filtering=config.texture_filtering && config.filter_shading;
        if (detail && projected_radius >= 20 && m.kind != BodyKind::Sun && m.kind != BodyKind::Custom && m.design->surface_detail > 0) {
            m.detail = &solar_detail_map(m.kind, m.venus_surface_pass ? SolarShapeLayer::VenusRadar :
                                                                 SolarShapeLayer::Visible);
        }
    };
    struct CloudDraw {
        const BodyState* body;
        const BodySpec* spec;
        int index;
        double scale_factor;
        double view_position;
    };
    struct RingDraw {
        const BodyState* body;
        const BodySpec* spec;
        int index;
        double scale_factor;
        double view_position;
    };
    std::vector<CloudDraw> clouds;
    std::vector<RingDraw> rings;
    std::vector<CloudDraw> atmospheres;
    for (const auto& body : snapshot.bodies) {
        const auto found = std::find_if(project.bodies.begin(), project.bodies.end(),
                                        [&](const BodySpec& item) { return item.id == body.id; });
        if (found == project.bodies.end()) continue;
        const int index = static_cast<int>(found - project.bodies.begin());
        Material material{found->appearance, parse_color(found->appearance.primary),
                          parse_color(found->appearance.secondary), found->kind==BodyKind::Sun || (!project.solar_system && index==0)};
        material.time = snapshot.time;
        double scale_factor = project.display_scale;
        if (project.solar_system && found->kind!=BodyKind::Custom) {
            material.kind = found->kind;
            material.design = &found->design;
            if (found->kind == BodyKind::Venus) {
                material.color_map = &solar_texture(found->kind, AssetLayer::VenusSurface);
                material.venus_surface_pass = true;
            } else {
                material.color_map = &solar_texture(found->kind, AssetLayer::Color);
            }
            if (found->kind == BodyKind::Saturn) {
                material.ring_map = &solar_texture(found->kind, AssetLayer::Ring);
            }
            scale_factor = found->display_radius * project.display_scale / found->radius;
        }
        if(project.solar_system && found->kind==BodyKind::Custom && found->id=="moon") {
            material.design=&found->design;
            material.color_map=&lunar_texture();
        }
        scale_factor=visible_body_radius(project,*found,body.radius,config.true_scale)/body.radius;
        material.spec=&*found;material.id=body.id;
        if(config.impact_effects) material.impact_patches=impact_surface_patches(*found,snapshot,material.kind);
        configure(material, body, scale_factor, true);
        draw_sphere(rasterizer, body, material, index, scale_factor, snapshot.time);
        const double view_position = body.position.x * std::sin(config.camera.yaw) *
                                         std::cos(config.camera.pitch) +
                                     body.position.y * std::sin(config.camera.pitch) + body.position.z*std::cos(config.camera.yaw)*std::cos(config.camera.pitch);
        rings.push_back({&body, &*found, index, scale_factor, view_position});
        if (project.solar_system) atmospheres.push_back({&body, &*found, index, scale_factor, view_position});
        if (project.solar_system && found->design.cloud_opacity > 0.0 &&
            (found->kind == BodyKind::Venus || found->kind == BodyKind::Earth)) {
            clouds.push_back({&body, &*found, index, scale_factor, view_position});
        }
    }
    for (const auto& trail : snapshot.reference_trails) {
        const auto found = std::find_if(project.bodies.begin(), project.bodies.end(),
                                        [&](const BodySpec& body) { return body.id == trail.id; });
        if (found != project.bodies.end()) {
            rasterizer.trail(trail, {0.95, 0.64, 0.24},
                             static_cast<int>(found - project.bodies.begin()),
                             TraceSurface::ReferenceTrail);
        }
    }
    for (const auto& trail : snapshot.trails) {
        const auto found = std::find_if(project.bodies.begin(), project.bodies.end(),
                                        [&](const BodySpec& body) { return body.id == trail.id; });
        if (found != project.bodies.end()) {
            rasterizer.trail(trail, parse_color(found->appearance.primary),
                             static_cast<int>(found - project.bodies.begin()));
        }
    }
    std::stable_sort(rings.begin(), rings.end(),
                     [](const RingDraw& a, const RingDraw& b) {
                         return a.view_position < b.view_position;
                     });
    for (const RingDraw& ring : rings) {
        const BodySpec& spec = *ring.spec;
        Material material{spec.appearance, parse_color(spec.appearance.primary),
                          parse_color(spec.appearance.secondary), ring.index == 0};
        if (project.solar_system && spec.kind!=BodyKind::Custom) {
            material.kind = spec.kind;
            material.design = &spec.design;
            if (spec.kind == BodyKind::Saturn) {
                material.ring_map = &solar_texture(spec.kind, AssetLayer::Ring);
            }
        }
        configure(material, *ring.body, ring.scale_factor, false);
        draw_ring(rasterizer, *ring.body, material, ring.index, ring.scale_factor);
    }
    std::stable_sort(clouds.begin(), clouds.end(),
                     [](const CloudDraw& a, const CloudDraw& b) {
                         return a.view_position < b.view_position;
                     });
    for (const CloudDraw& cloud : clouds) {
        const BodySpec& spec = *cloud.spec;
        Material material{spec.appearance, parse_color(spec.appearance.primary),
                          parse_color(spec.appearance.secondary), cloud.index == 0};
        material.kind = spec.kind;
        material.design = &spec.design;
        material.color_map = &solar_texture(spec.kind, AssetLayer::Color);
        material.time = snapshot.time;
        if(config.impact_effects && spec.kind==BodyKind::Venus)
            material.impact_patches=impact_surface_patches(spec,snapshot);
        if (spec.kind == BodyKind::Venus) material.venus_cloud_pass = true;
        else {
            material.cloud_pass = true;
            material.cloud_map = &solar_texture(spec.kind, AssetLayer::Clouds);
        }
        configure(material, *cloud.body, cloud.scale_factor, spec.kind == BodyKind::Venus);
        rasterizer.begin_cloud_layer();
        draw_sphere(rasterizer, *cloud.body, material, cloud.index,
                    cloud.scale_factor, snapshot.time);
    }
    std::stable_sort(atmospheres.begin(), atmospheres.end(),
                     [](const CloudDraw& a, const CloudDraw& b) { return a.view_position < b.view_position; });
    for (const auto& atmosphere : atmospheres) {
        const auto& spec = *atmosphere.spec;
        Material material{spec.appearance, {}, {}, false};
        material.kind = spec.kind; material.design = &spec.design;
        configure(material, *atmosphere.body, atmosphere.scale_factor, false);
        rasterizer.atmosphere(material, atmosphere.index);
    }
    if(config.impact_effects) {
        Project impact_project=project;
        if(config.true_scale) {
            impact_project.display_scale=1;
            for(auto& body:impact_project.bodies) body.display_radius=body.radius;
        }
        const auto sprites=impact_sprites(impact_project,snapshot);
        for(std::size_t i=0;i<sprites.size();++i) rasterizer.impact(sprites[i],i);
    }
    rasterizer.execute();
    RenderFrame frame = rasterizer.resolve();
    if(config.bloom>0 && config.trace_x<0 && optical_sun) {
        ScreenVertex center{};
        if(rasterizer.project(optical_sun->center,center)) {
            const double radius=config.height*optical_sun->radius/(2*half_fov_tangent*center.depth);
            const double width=std::max(2.0,radius*.45);
            for(int y=0;y<config.height;++y)for(int x=0;x<config.width;++x) {
                const auto pixel=std::size_t(y)*config.width+x;
                if(frame.depth[pixel]<center.depth-optical_sun->radius)continue;
                const double d=std::hypot(x+.5-center.x,y+.5-center.y);
                if(d<radius||d>radius+width*5)continue;
                const double glow=config.bloom*std::exp(-(d-radius)/width)*.4;
                for(int c=0;c<3;++c)frame.linear_rgb[pixel*3+c]+=float(glow*(c==0?1:c==1?.5:.12));
                const auto mapped=display_transform({frame.linear_rgb[pixel*3],frame.linear_rgb[pixel*3+1],frame.linear_rgb[pixel*3+2]},config.exposure_ev,config.tone_mapping);
                for(int c=0;c<3;++c)frame.image.rgb[pixel*3+c]=to_byte(mapped[c]);
            }
        }
    }
    frame.render_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - start).count();
    frame.panel_render_ms[0] = frame.render_ms;
    frame.panel_sampling[0] = config.sampling;
    rasterizer.trace_pixel(frame);
    return frame;
}

} // namespace planet_sandbox
