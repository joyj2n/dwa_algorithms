#ifndef NPY_LOADER_HPP
#define NPY_LOADER_HPP

#include <vector>
#include <string>
#include <fstream>
#include <iostream>
#include <Eigen/Dense>

namespace dwa_planner_cpp {
namespace utils {

/**
 * Python의 .npy 파일에서 global path를 로드하는 유틸리티 클래스
 * 단순화된 구현으로 기본적인 .npy 형식만 지원합니다.
 */
class NPYLoader {
public:
    /**
     * .npy 파일에서 2D points (x, y)를 로드합니다.
     * 
     * @param filename NPY 파일 경로
     * @return 로드된 2D 점들의 벡터
     */
    static std::vector<Eigen::Vector2d> loadPath(const std::string& filename) {
        std::vector<Eigen::Vector2d> points;
        std::ifstream file(filename, std::ios::binary);
        
        if (!file.is_open()) {
            std::cerr << "Error: Could not open file " << filename << std::endl;
            return points;
        }
        
        // NPY 헤더 파싱
        char magic[6];
        file.read(magic, 6);
        
        // 매직 넘버 체크
        if (magic[0] != '\x93' || magic[1] != 'N' || magic[2] != 'U' || magic[3] != 'M' ||
            magic[4] != 'P' || magic[5] != 'Y') {
            std::cerr << "Error: Not a valid .npy file" << std::endl;
            return points;
        }
        
        // 버전 정보
        uint8_t major_version, minor_version;
        file.read(reinterpret_cast<char*>(&major_version), 1);
        file.read(reinterpret_cast<char*>(&minor_version), 1);
        
        // 헤더 길이 읽기
        uint16_t header_len;
        file.read(reinterpret_cast<char*>(&header_len), 2);
        
        // 헤더 문자열 읽기
        std::vector<char> header(header_len);
        file.read(header.data(), header_len);
        std::string header_str(header.begin(), header.end());
        
        // 헤더에서 shape 추출 (간단한 구현)
        size_t shape_start = header_str.find("(");
        size_t shape_end = header_str.find(")");
        if (shape_start == std::string::npos || shape_end == std::string::npos) {
            std::cerr << "Error: Could not parse shape information" << std::endl;
            return points;
        }
        
        std::string shape_str = header_str.substr(shape_start + 1, shape_end - shape_start - 1);
        size_t comma_pos = shape_str.find(",");
        if (comma_pos == std::string::npos) {
            std::cerr << "Error: Invalid shape format" << std::endl;
            return points;
        }
        
        // 행과 열 수 파싱
        size_t num_rows = std::stoi(shape_str.substr(0, comma_pos));
        size_t num_cols = 0;
        if (comma_pos + 1 < shape_str.size()) {
            num_cols = std::stoi(shape_str.substr(comma_pos + 1));
        } else {
            num_cols = 2; // 기본적으로 x, y 좌표 2개 가정
        }
        
        // 데이터가 float32 또는 float64라고 가정
        bool is_float32 = header_str.find("float32") != std::string::npos;
        size_t element_size = is_float32 ? 4 : 8;
        
        // 데이터 읽기
        points.reserve(num_rows);
        for (size_t i = 0; i < num_rows; ++i) {
            double x, y;
            
            if (is_float32) {
                float x_f, y_f;
                file.read(reinterpret_cast<char*>(&x_f), sizeof(float));
                file.read(reinterpret_cast<char*>(&y_f), sizeof(float));
                x = static_cast<double>(x_f);
                y = static_cast<double>(y_f);
            } else {
                file.read(reinterpret_cast<char*>(&x), sizeof(double));
                file.read(reinterpret_cast<char*>(&y), sizeof(double));
            }
            
            points.emplace_back(x, y);
        }
        
        return points;
    }
};

} // namespace utils
} // namespace dwa_planner_cpp

#endif // NPY_LOADER_HPP 