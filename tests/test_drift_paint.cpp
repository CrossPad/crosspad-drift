#include <catch2/catch_test_macros.hpp>

#include "DriftPaint.hpp"

#include <cmath>
#include <cstdlib>
#include <memory>
#include <vector>

using namespace drift;

namespace {

/// A panel that gets only what commit() says has changed.
struct Panel {
    std::unique_ptr<Painter> p = std::make_unique<Painter>();
    std::vector<uint16_t> px = std::vector<uint16_t>(Painter::W * Painter::H, 0);
    int places = 0, sent = 0;

    void put(std::vector<uint16_t>& to, int x1, int y1, int x2, int y2)
    {
        for (int y = y1; y <= y2; ++y) {
            const uint16_t* r = p->row(y, x1, x2);
            for (int x = x1; x <= x2; ++x) to[(size_t)(y * Painter::W + x)] = r[x - x1];
        }
    }
    void frame()
    {
        Rect out[Painter::kRects];
        places = p->commit(out);
        sent = 0;
        REQUIRE(places <= Painter::kRects);
        for (int i = 0; i < places; ++i) {
            const Rect& r = out[i];
            REQUIRE((r.x1 >= 0 && r.y1 >= 0 && r.x2 < Painter::W && r.y2 < Painter::H && !r.empty()));
            put(px, r.x1, r.y1, r.x2, r.y2);
            sent += (r.x2 - r.x1 + 1) * (r.y2 - r.y1 + 1);
        }
    }
    std::vector<uint16_t> whole()
    {
        std::vector<uint16_t> w(px.size());
        put(w, 0, 0, Painter::W - 1, Painter::H - 1);
        return w;
    }
};

float dice() { return (float)std::rand() / (float)RAND_MAX; }

/// Frame @p f of a busy night.
void scene(Painter::Scene& s, int f, bool glows)
{
    s.top = 0x1A1A2E, s.bottom = 0x0A0F18, s.a = 0xFF6FA8, s.b = 0x4EA6D3;
    const float t = (float)f * 0.05f;
    for (int i = 0; i < 4 && glows; ++i)
        s.glow[i] = {160 + 100 * std::sin(t + (float)i), 100 + 42 * std::cos(t * 0.7f + (float)i), (uint8_t)(120 + 30 * i)};
    for (int i = 0; i < Painter::kRain; ++i) s.rain[i] = {(int16_t)(i * 13 - 3), (int16_t)((i * 37 + f * 9) % 270 - 20), 1, 9, 80, 0};
    for (auto& d : s.speck) d = {(int16_t)(dice() * 319), (int16_t)(dice() * 239), 1, 1, (uint8_t)(f & 1 ? 0 : 90), 0};
    for (int i = 0; i < Painter::kStars; ++i) {
        const uint8_t z = (uint8_t)(2 + (i + f) % 5);
        s.star[i] = {(int16_t)(i * 15), (int16_t)(30 + i * 5), z, z, (uint8_t)(i * 12), 1};
    }
    for (int i = 0; i < Painter::kGrains; ++i) s.grain[i] = {(int16_t)(i * 20), (int16_t)(200 - f - i), 2, 2, (uint8_t)(i * 14), 0};
    for (int k = 0; k < 4; ++k) {
        s.curve[k].opa = (uint8_t)(90 - 15 * k);
        for (int i = 0; i < Painter::kPoints; ++i)
            s.curve[k].y[i] = (int16_t)((172 + 12 * k + 4 * std::sin((float)i * 0.2f + t)) * Painter::kUnit);
    }
    for (int i = 0; i < Painter::kRings; ++i) s.ring[i] = {std::fmod((float)(f * 4 + i * 60), 260.0f), (uint8_t)(f % 9 ? 100 : 0)};
}

} // namespace

TEST_CASE("the places that changed are all of them: the panel shows what a whole repaint would")
{
    for (bool glows : {true, false}) {
        Panel s;
        for (int f = 0; f < 60; ++f) {
            scene(s.p->next, f, glows && f > 5);
            if (f == 30) s.p->next.frozen = true;
            if (f == 40) s.p->next.a = 0xC6FF47;
            s.frame();
            REQUIRE(s.px == s.whole());
        }
    }
}

TEST_CASE("a frame like the one before sends nothing, a few small things send only the places around them")
{
    Panel s;
    Painter::Scene& n = s.p->next;
    n.top = 0x1A1A2E, n.bottom = 0x0A0F18;
    s.frame();
    CHECK(s.sent == Painter::W * Painter::H);
    s.frame();
    CHECK(s.places == 0);
    n.star[3] = {100, 60, 6, 6, 200, 1};
    s.frame();
    CHECK(s.sent == 36);
    for (int i = 0; i < Painter::kRain; ++i) n.rain[i] = {(int16_t)(i * 13), (int16_t)(i * 9), 1, 9, 80, 0};
    s.frame();
    for (auto& d : n.rain) d.y = (int16_t)(d.y + 9);
    s.frame();
    CHECK(s.places <= Painter::kRain / 2);     // a place costs more than the sky between two drops
    CHECK(s.sent < Painter::W * Painter::H / 5);
}

TEST_CASE("the sky goes from the top colour to the bottom one, no step past the panel's range")
{
    Panel s;
    Painter::Scene& n = s.p->next;
    n.top = 0xFFFFFF, n.bottom = 0x000000, n.a = n.b = 0xFFFFFF;
    for (auto& g : n.glow) g = {160, 120, 255};
    s.frame();
    for (int x = 0; x < Painter::W; ++x) CHECK(s.px[(size_t)x] == 0xFFFF);
    CHECK((s.px[120 * Painter::W + 160] >> 5 & 63) >= 62);
    int before = 63;
    for (int y = 0; y < Painter::H; y += 4) {  // the far left: no glow there
        int g = 0;
        for (int k = 0; k < 16; ++k) g += s.px[(size_t)((y + k / 4) * Painter::W + k % 4)] >> 5 & 63;
        CHECK(g / 16 <= before);
        before = g / 16;
    }
    CHECK(before <= 1);
}
