#pragma once
#include "relative_navigation_shape_rules.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// Test-only extension for the FULL 64-frame, 130-dimensional original input
// history. Existing schema-1/34-dimensional grids retain their original parser
// and rule bit-for-bit. No missing dimension is filled with a zero innovation.
struct FaultInputGrid {
    bool valid{};unsigned dimensions{};std::vector<std::vector<uint32_t>> words;
    explicit FaultInputGrid(const nlohmann::json& raw) {
        try {
            if(raw.at("schema_version")==1){ShapeSobolGrid old(raw);if(!old.valid)return;dimensions=34;words=std::move(old.words);valid=true;return;}
            if(raw.at("schema_version")!=2||raw.at("dimensions")!=130||raw.at("base_points")!=1024||raw.at("bits")!=30||
               raw.at("kind")!="fixed_digital_shift_Sobol_words"||raw.at("random_scramble")!=false||raw.at("shift_multiplier")!=2654435769ULL)return;
            const auto& data=raw.at("words");if(!data.is_array()||data.size()!=1024)return;
            for(const auto& row:data){if(!row.is_array()||row.size()!=130)return;std::vector<uint32_t> next;
                for(const auto& word:row){if(!word.is_number_unsigned()||word.get<uint64_t>()>=(uint64_t(1)<<30))return;next.push_back(word.get<uint32_t>());}
                words.push_back(std::move(next));}
            dimensions=130;valid=true;
        }catch(const std::exception&){valid=false;}
    }
};
inline std::vector<ShapePoint> faultInputRule(unsigned dimension,unsigned count,const FaultInputGrid& grid) {
    if(!grid.valid||!dimension||dimension>grid.dimensions||(count!=128&&count!=512&&count!=2048))return {};
    std::vector<ShapePoint> points;
    for(size_t k=0;k<count/2;++k){std::vector<double> value(dimension),negative(dimension);
        for(unsigned j=0;j<dimension;++j){const double p=std::ldexp(double(grid.words[k][j])+.5,-30);value[j]=shapeNormalQuantile(p);negative[j]=-value[j];}
        points.push_back({std::move(value),1.L/count});points.push_back({std::move(negative),1.L/count});}
    return points;
}
} // namespace test_local::relative_navigation::conditional_likelihood
