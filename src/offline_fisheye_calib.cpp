#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/stat.h>
#include <sys/types.h>
#include <vector>

#include <pcl/PCLPointCloud2.h>

#include "lidar_detect.hpp"
#include "qr_detect.hpp"

namespace
{
enum class OfflineLidarType
{
    Auto,
    Solid,
    Mech
};

struct OfflineOptions
{
    std::string image_path;
    std::string pcd_path;
    std::string intrinsics_path;
    std::string output_dir;
    std::string distortion_model;
    OfflineLidarType lidar_type = OfflineLidarType::Auto;

    double x_min = 1.5;
    double x_max = 3.0;
    double y_min = -1.5;
    double y_max = 2.0;
    double z_min = -0.5;
    double z_max = 2.0;

    double marker_size = 0.2;
    double delta_width_qr_center = 0.55;
    double delta_height_qr_center = 0.35;
    double delta_width_circles = 0.5;
    double delta_height_circles = 0.4;
    double circle_radius = 0.12;
    int min_detected_markers = 3;
};

std::string toLower(std::string value)
{
    std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return value;
}

std::string lidarTypeToString(OfflineLidarType lidar_type)
{
    switch (lidar_type)
    {
        case OfflineLidarType::Solid:
            return "solid";
        case OfflineLidarType::Mech:
            return "mech";
        default:
            return "auto";
    }
}

void printUsage(const char *program)
{
    std::cout
        << "Usage: " << program << " --image <path> --pcd <path> --intrinsics <path> --output_dir <dir> [options]\n"
        << "Options:\n"
        << "  --distortion_model <equidistant|fisheye|pinhole>\n"
        << "  --lidar_type <auto|solid|mech>\n"
        << "  --x_min <value> --x_max <value> --y_min <value> --y_max <value> --z_min <value> --z_max <value>\n"
        << "  --marker_size <value>\n"
        << "  --delta_width_qr_center <value> --delta_height_qr_center <value>\n"
        << "  --delta_width_circles <value> --delta_height_circles <value>\n"
        << "  --circle_radius <value>\n"
        << "  --min_detected_markers <value>\n"
        << "  --help\n";
}

bool parseDoubleArg(int argc, char **argv, int &index, double &target)
{
    if (index + 1 >= argc) return false;
    target = std::stod(argv[++index]);
    return true;
}

bool parseIntArg(int argc, char **argv, int &index, int &target)
{
    if (index + 1 >= argc) return false;
    target = std::stoi(argv[++index]);
    return true;
}

bool parseStringArg(int argc, char **argv, int &index, std::string &target)
{
    if (index + 1 >= argc) return false;
    target = argv[++index];
    return true;
}

bool parseArguments(int argc, char **argv, OfflineOptions &options, bool &show_help)
{
    show_help = false;
    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];

        if (arg == "--help" || arg == "-h")
        {
            show_help = true;
            return false;
        }
        if (arg == "--image")
        {
            if (!parseStringArg(argc, argv, i, options.image_path)) return false;
        }
        else if (arg == "--pcd")
        {
            if (!parseStringArg(argc, argv, i, options.pcd_path)) return false;
        }
        else if (arg == "--intrinsics")
        {
            if (!parseStringArg(argc, argv, i, options.intrinsics_path)) return false;
        }
        else if (arg == "--output_dir")
        {
            if (!parseStringArg(argc, argv, i, options.output_dir)) return false;
        }
        else if (arg == "--distortion_model")
        {
            if (!parseStringArg(argc, argv, i, options.distortion_model)) return false;
            options.distortion_model = toLower(options.distortion_model);
        }
        else if (arg == "--lidar_type")
        {
            std::string value;
            if (!parseStringArg(argc, argv, i, value)) return false;
            value = toLower(value);
            if (value == "auto")
                options.lidar_type = OfflineLidarType::Auto;
            else if (value == "solid")
                options.lidar_type = OfflineLidarType::Solid;
            else if (value == "mech" || value == "mechanical")
                options.lidar_type = OfflineLidarType::Mech;
            else
                return false;
        }
        else if (arg == "--x_min")
        {
            if (!parseDoubleArg(argc, argv, i, options.x_min)) return false;
        }
        else if (arg == "--x_max")
        {
            if (!parseDoubleArg(argc, argv, i, options.x_max)) return false;
        }
        else if (arg == "--y_min")
        {
            if (!parseDoubleArg(argc, argv, i, options.y_min)) return false;
        }
        else if (arg == "--y_max")
        {
            if (!parseDoubleArg(argc, argv, i, options.y_max)) return false;
        }
        else if (arg == "--z_min")
        {
            if (!parseDoubleArg(argc, argv, i, options.z_min)) return false;
        }
        else if (arg == "--z_max")
        {
            if (!parseDoubleArg(argc, argv, i, options.z_max)) return false;
        }
        else if (arg == "--marker_size")
        {
            if (!parseDoubleArg(argc, argv, i, options.marker_size)) return false;
        }
        else if (arg == "--delta_width_qr_center")
        {
            if (!parseDoubleArg(argc, argv, i, options.delta_width_qr_center)) return false;
        }
        else if (arg == "--delta_height_qr_center")
        {
            if (!parseDoubleArg(argc, argv, i, options.delta_height_qr_center)) return false;
        }
        else if (arg == "--delta_width_circles")
        {
            if (!parseDoubleArg(argc, argv, i, options.delta_width_circles)) return false;
        }
        else if (arg == "--delta_height_circles")
        {
            if (!parseDoubleArg(argc, argv, i, options.delta_height_circles)) return false;
        }
        else if (arg == "--circle_radius")
        {
            if (!parseDoubleArg(argc, argv, i, options.circle_radius)) return false;
        }
        else if (arg == "--min_detected_markers")
        {
            if (!parseIntArg(argc, argv, i, options.min_detected_markers)) return false;
        }
        else
        {
            return false;
        }
    }

    return !options.image_path.empty() && !options.pcd_path.empty() &&
           !options.intrinsics_path.empty() && !options.output_dir.empty();
}

bool ensureDirectory(const std::string &directory)
{
    if (directory.empty()) return false;

    std::string current;
    if (directory.front() == '/')
    {
        current = "/";
    }

    std::stringstream ss(directory);
    std::string part;
    while (std::getline(ss, part, '/'))
    {
        if (part.empty()) continue;
        if (!current.empty() && current.back() != '/') current += "/";
        current += part;

        if (mkdir(current.c_str(), 0755) != 0 && errno != EEXIST)
        {
            return false;
        }
    }

    return true;
}

bool readDoubleNode(const cv::FileStorage &fs, const std::string &key, double &value)
{
    const cv::FileNode node = fs[key];
    if (node.empty()) return false;
    value = static_cast<double>(node);
    return true;
}

bool readStringNode(const cv::FileStorage &fs, const std::string &key, std::string &value)
{
    const cv::FileNode node = fs[key];
    if (node.empty()) return false;
    node >> value;
    return !value.empty();
}

bool readVectorNode(const cv::FileStorage &fs, const std::string &key, std::vector<double> &values)
{
    values.clear();
    const cv::FileNode node = fs[key];
    if (node.empty()) return false;

    if (node.isSeq())
    {
        for (const auto &entry : node)
        {
            values.push_back(static_cast<double>(entry));
        }
        return !values.empty();
    }

    cv::Mat mat;
    node >> mat;
    if (mat.empty()) return false;

    cv::Mat flattened = mat.reshape(1, 1);
    flattened.convertTo(flattened, CV_64F);
    values.assign(flattened.ptr<double>(), flattened.ptr<double>() + flattened.cols);
    return !values.empty();
}

bool loadIntrinsics(const OfflineOptions &options, Params &params)
{
    cv::FileStorage fs(options.intrinsics_path, cv::FileStorage::READ);
    if (!fs.isOpened())
    {
        std::cerr << BOLDRED << "[offline] Failed to open intrinsics file: "
                  << options.intrinsics_path << RESET << std::endl;
        return false;
    }

    std::vector<double> values;
    cv::Mat camera_matrix;

    if (readVectorNode(fs, "intrinsics", values) && values.size() >= 4)
    {
        params.fx = values[0];
        params.fy = values[1];
        params.cx = values[2];
        params.cy = values[3];
    }
    else if (!fs["camera_matrix"].empty())
    {
        fs["camera_matrix"] >> camera_matrix;
    }
    else if (!fs["K"].empty())
    {
        fs["K"] >> camera_matrix;
    }
    else if (!fs["cameraMatrix"].empty())
    {
        fs["cameraMatrix"] >> camera_matrix;
    }

    if (!camera_matrix.empty())
    {
        cv::Mat matrix64;
        camera_matrix.convertTo(matrix64, CV_64F);
        cv::Mat flat = matrix64.reshape(1, 1);
        if (flat.total() >= 9)
        {
            params.fx = flat.at<double>(0, 0);
            params.cx = flat.at<double>(0, 2);
            params.fy = flat.at<double>(0, 4);
            params.cy = flat.at<double>(0, 5);
        }
    }

    readDoubleNode(fs, "fx", params.fx);
    readDoubleNode(fs, "fy", params.fy);
    readDoubleNode(fs, "cx", params.cx);
    readDoubleNode(fs, "cy", params.cy);

    std::string distortion_model;
    if (readStringNode(fs, "distortion_model", distortion_model) ||
        readStringNode(fs, "camera_model", distortion_model))
    {
        params.distortion_model = toLower(distortion_model);
    }

    if (!options.distortion_model.empty())
    {
        params.distortion_model = options.distortion_model;
    }

    values.clear();
    readVectorNode(fs, "distortion_coefficients", values) ||
        readVectorNode(fs, "distortion_coeffs", values) ||
        readVectorNode(fs, "distCoeffs", values) ||
        readVectorNode(fs, "D", values);

    readDoubleNode(fs, "k1", params.k1);
    readDoubleNode(fs, "k2", params.k2);
    readDoubleNode(fs, "k3", params.k3);
    readDoubleNode(fs, "k4", params.k4);
    readDoubleNode(fs, "p1", params.p1);
    readDoubleNode(fs, "p2", params.p2);

    const bool is_fisheye = (params.distortion_model == "equidistant" ||
                             params.distortion_model == "fisheye");
    if (!values.empty())
    {
        params.k1 = values[0];
        if (values.size() > 1) params.k2 = values[1];
        if (is_fisheye)
        {
            if (values.size() > 2) params.k3 = values[2];
            if (values.size() > 3) params.k4 = values[3];
        }
        else
        {
            if (values.size() > 2) params.p1 = values[2];
            if (values.size() > 3) params.p2 = values[3];
        }
    }

    if (params.fx == 0.0 || params.fy == 0.0)
    {
        std::cerr << BOLDRED << "[offline] Missing camera intrinsics in "
                  << options.intrinsics_path << RESET << std::endl;
        return false;
    }

    return true;
}

double readFieldValue(const std::uint8_t *point_data, const pcl::PCLPointField &field)
{
    switch (field.datatype)
    {
        case pcl::PCLPointField::FLOAT32:
        {
            float value;
            std::memcpy(&value, point_data + field.offset, sizeof(float));
            return value;
        }
        case pcl::PCLPointField::FLOAT64:
        {
            double value;
            std::memcpy(&value, point_data + field.offset, sizeof(double));
            return value;
        }
        case pcl::PCLPointField::UINT16:
        {
            std::uint16_t value;
            std::memcpy(&value, point_data + field.offset, sizeof(std::uint16_t));
            return value;
        }
        case pcl::PCLPointField::UINT8:
        {
            std::uint8_t value;
            std::memcpy(&value, point_data + field.offset, sizeof(std::uint8_t));
            return value;
        }
        case pcl::PCLPointField::INT16:
        {
            std::int16_t value;
            std::memcpy(&value, point_data + field.offset, sizeof(std::int16_t));
            return value;
        }
        case pcl::PCLPointField::INT32:
        {
            std::int32_t value;
            std::memcpy(&value, point_data + field.offset, sizeof(std::int32_t));
            return value;
        }
        default:
            return 0.0;
    }
}

bool loadPointCloud(const OfflineOptions &options,
                    pcl::PointCloud<Common::Point>::Ptr &cloud,
                    OfflineLidarType &resolved_lidar_type)
{
    pcl::PCLPointCloud2 cloud_blob;
    if (pcl::io::loadPCDFile(options.pcd_path, cloud_blob) != 0)
    {
        std::cerr << BOLDRED << "[offline] Failed to load PCD file: "
                  << options.pcd_path << RESET << std::endl;
        return false;
    }

    const pcl::PCLPointField *x_field = nullptr;
    const pcl::PCLPointField *y_field = nullptr;
    const pcl::PCLPointField *z_field = nullptr;
    const pcl::PCLPointField *ring_field = nullptr;
    const pcl::PCLPointField *line_field = nullptr;

    for (const auto &field : cloud_blob.fields)
    {
        const std::string name = toLower(field.name);
        if (name == "x") x_field = &field;
        else if (name == "y") y_field = &field;
        else if (name == "z") z_field = &field;
        else if (name == "ring") ring_field = &field;
        else if (name == "line") line_field = &field;
    }

    if (x_field == nullptr || y_field == nullptr || z_field == nullptr)
    {
        std::cerr << BOLDRED << "[offline] PCD file is missing x/y/z fields." << RESET << std::endl;
        return false;
    }

    cloud.reset(new pcl::PointCloud<Common::Point>);
    const std::size_t point_count = static_cast<std::size_t>(cloud_blob.width) * cloud_blob.height;
    cloud->reserve(point_count);

    for (std::size_t i = 0; i < point_count; ++i)
    {
        const std::uint8_t *point_data = &cloud_blob.data[i * cloud_blob.point_step];
        Common::Point point;
        point.x = static_cast<float>(readFieldValue(point_data, *x_field));
        point.y = static_cast<float>(readFieldValue(point_data, *y_field));
        point.z = static_cast<float>(readFieldValue(point_data, *z_field));

        if (ring_field != nullptr)
            point.ring = static_cast<std::uint16_t>(readFieldValue(point_data, *ring_field));
        else if (line_field != nullptr)
            point.ring = static_cast<std::uint16_t>(readFieldValue(point_data, *line_field));
        else
            point.ring = 0xFFFF;

        cloud->push_back(point);
    }

    if (options.lidar_type == OfflineLidarType::Auto)
    {
        resolved_lidar_type = (ring_field != nullptr) ? OfflineLidarType::Mech : OfflineLidarType::Solid;
        if (line_field != nullptr) resolved_lidar_type = OfflineLidarType::Solid;
    }
    else
    {
        resolved_lidar_type = options.lidar_type;
    }

    return true;
}

cv::Point2f projectPointToImage(const cv::Point3f &point,
                                const cv::Mat &camera_matrix,
                                const cv::Mat &dist_coeffs)
{
    std::vector<cv::Point3f> object_points{point};
    std::vector<cv::Point2f> image_points;
    cv::projectPoints(object_points,
                      cv::Mat::zeros(3, 1, CV_64F),
                      cv::Mat::zeros(3, 1, CV_64F),
                      camera_matrix,
                      dist_coeffs,
                      image_points);
    return image_points.front();
}

cv::Mat createReprojectionImage(const cv::Mat &input_image,
                                const pcl::PointCloud<Common::Point>::Ptr &cloud,
                                const pcl::PointCloud<pcl::PointXYZ>::Ptr &lidar_centers,
                                const pcl::PointCloud<pcl::PointXYZ>::Ptr &camera_centers,
                                const Eigen::Matrix4f &transformation,
                                const cv::Mat &camera_matrix,
                                const cv::Mat &dist_coeffs)
{
    cv::Mat visualization;
    if (input_image.channels() == 1)
        cv::cvtColor(input_image, visualization, cv::COLOR_GRAY2BGR);
    else
        input_image.copyTo(visualization);

    std::vector<cv::Point3f> projected_cloud_points;
    projected_cloud_points.reserve(std::min<std::size_t>(cloud->size(), 5000));

    const std::size_t step = std::max<std::size_t>(1, cloud->size() / 5000);
    for (std::size_t i = 0; i < cloud->size(); i += step)
    {
        const auto &point = cloud->points[i];
        Eigen::Vector4f transformed =
            transformation * Eigen::Vector4f(point.x, point.y, point.z, 1.0f);
        if (transformed(2) <= 0.0f) continue;
        projected_cloud_points.emplace_back(transformed(0), transformed(1), transformed(2));
    }

    if (!projected_cloud_points.empty())
    {
        std::vector<cv::Point2f> image_points;
        cv::projectPoints(projected_cloud_points,
                          cv::Mat::zeros(3, 1, CV_64F),
                          cv::Mat::zeros(3, 1, CV_64F),
                          camera_matrix,
                          dist_coeffs,
                          image_points);

        for (const auto &uv : image_points)
        {
            const int u = static_cast<int>(std::round(uv.x));
            const int v = static_cast<int>(std::round(uv.y));
            if (u >= 0 && u < visualization.cols && v >= 0 && v < visualization.rows)
            {
                cv::circle(visualization, cv::Point(u, v), 1, cv::Scalar(255, 180, 0), -1);
            }
        }
    }

    for (const auto &point : camera_centers->points)
    {
        const cv::Point2f uv = projectPointToImage(cv::Point3f(point.x, point.y, point.z),
                                                   camera_matrix, dist_coeffs);
        cv::drawMarker(visualization, uv, cv::Scalar(0, 255, 0),
                       cv::MARKER_CROSS, 18, 2);
    }

    for (const auto &point : lidar_centers->points)
    {
        Eigen::Vector4f transformed =
            transformation * Eigen::Vector4f(point.x, point.y, point.z, 1.0f);
        if (transformed(2) <= 0.0f) continue;
        const cv::Point2f uv = projectPointToImage(
            cv::Point3f(transformed(0), transformed(1), transformed(2)),
            camera_matrix,
            dist_coeffs);
        cv::drawMarker(visualization, uv, cv::Scalar(0, 0, 255),
                       cv::MARKER_TILTED_CROSS, 18, 2);
    }

    return visualization;
}

cv::Mat makeCameraMatrix(const Params &params)
{
    cv::Mat camera_matrix = (cv::Mat_<double>(3, 3) << params.fx, 0.0, params.cx,
                              0.0, params.fy, params.cy,
                              0.0, 0.0, 1.0);
    return camera_matrix;
}

cv::Mat makeDistCoeffsForSave(const Params &params)
{
    const bool is_fisheye = (params.distortion_model == "equidistant" ||
                             params.distortion_model == "fisheye");
    if (is_fisheye)
    {
        return (cv::Mat_<double>(4, 1) << params.k1, params.k2, params.k3, params.k4);
    }
    return (cv::Mat_<double>(4, 1) << params.k1, params.k2, params.p1, params.p2);
}

cv::Mat eigenToCvMat(const Eigen::Matrix4f &matrix)
{
    cv::Mat cv_matrix(4, 4, CV_64F);
    for (int row = 0; row < 4; ++row)
    {
        for (int col = 0; col < 4; ++col)
        {
            cv_matrix.at<double>(row, col) = static_cast<double>(matrix(row, col));
        }
    }
    return cv_matrix;
}

void writePointCloudSequence(cv::FileStorage &fs,
                             const std::string &key,
                             const pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud)
{
    fs << key << "[";
    for (const auto &point : cloud->points)
    {
        fs << "{"
           << "x" << point.x
           << "y" << point.y
           << "z" << point.z
           << "}";
    }
    fs << "]";
}

bool saveOfflineCalibration(const OfflineOptions &options,
                            const Params &params,
                            const OfflineLidarType lidar_type,
                            const Eigen::Matrix4f &transformation,
                            double rmse,
                            const pcl::PointCloud<pcl::PointXYZ>::Ptr &lidar_centers,
                            const pcl::PointCloud<pcl::PointXYZ>::Ptr &camera_centers)
{
    cv::FileStorage fs(options.output_dir + "/calib_result.yaml", cv::FileStorage::WRITE);
    if (!fs.isOpened())
    {
        std::cerr << BOLDRED << "[offline] Failed to open calib_result.yaml for writing."
                  << RESET << std::endl;
        return false;
    }

    cv::Mat transform = eigenToCvMat(transformation);
    cv::Mat rotation = transform(cv::Range(0, 3), cv::Range(0, 3)).clone();
    cv::Mat translation = transform(cv::Range(0, 3), cv::Range(3, 4)).clone();

    fs << "image_path" << options.image_path;
    fs << "pcd_path" << options.pcd_path;
    fs << "intrinsics_path" << options.intrinsics_path;
    fs << "distortion_model" << params.distortion_model;
    fs << "lidar_type" << lidarTypeToString(lidar_type);
    fs << "rmse" << rmse;
    fs << "camera_matrix" << makeCameraMatrix(params);
    fs << "distortion_coefficients" << makeDistCoeffsForSave(params);
    fs << "T_lidar_to_cam" << transform;
    fs << "R" << rotation;
    fs << "t" << translation;
    writePointCloudSequence(fs, "lidar_centers", lidar_centers);
    writePointCloudSequence(fs, "camera_centers", camera_centers);
    fs.release();
    return true;
}

Params buildParams(const OfflineOptions &options)
{
    Params params{};
    params.x_min = options.x_min;
    params.x_max = options.x_max;
    params.y_min = options.y_min;
    params.y_max = options.y_max;
    params.z_min = options.z_min;
    params.z_max = options.z_max;
    params.k1 = 0.0;
    params.k2 = 0.0;
    params.p1 = 0.0;
    params.p2 = 0.0;
    params.k3 = 0.0;
    params.k4 = 0.0;
    params.distortion_model = options.distortion_model.empty() ? "pinhole" : options.distortion_model;
    params.marker_size = options.marker_size;
    params.delta_width_qr_center = options.delta_width_qr_center;
    params.delta_height_qr_center = options.delta_height_qr_center;
    params.delta_width_circles = options.delta_width_circles;
    params.delta_height_circles = options.delta_height_circles;
    params.circle_radius = options.circle_radius;
    params.min_detected_markers = options.min_detected_markers;
    params.image_path = options.image_path;
    params.output_path = options.output_dir;
    return params;
}
}  // namespace

int main(int argc, char **argv)
{
    ros::init(argc, argv, "offline_fisheye_calib", ros::init_options::AnonymousName);

    OfflineOptions options;
    bool show_help = false;
    try
    {
        if (!parseArguments(argc, argv, options, show_help))
        {
            printUsage(argv[0]);
            return show_help ? 0 : 1;
        }
    }
    catch (const std::exception &e)
    {
        std::cerr << BOLDRED << "[offline] Invalid command line argument: "
                  << e.what() << RESET << std::endl;
        printUsage(argv[0]);
        return 1;
    }

    if (!ensureDirectory(options.output_dir))
    {
        std::cerr << BOLDRED << "[offline] Failed to create output directory: "
                  << options.output_dir << RESET << std::endl;
        return 1;
    }

    Params params = buildParams(options);
    if (!loadIntrinsics(options, params))
    {
        return 1;
    }

    cv::Mat image = cv::imread(options.image_path, cv::IMREAD_COLOR);
    if (image.empty())
    {
        std::cerr << BOLDRED << "[offline] Failed to load image: "
                  << options.image_path << RESET << std::endl;
        return 1;
    }

    pcl::PointCloud<Common::Point>::Ptr cloud_input;
    OfflineLidarType resolved_lidar_type = options.lidar_type;
    if (!loadPointCloud(options, cloud_input, resolved_lidar_type))
    {
        return 1;
    }

    std::cout << BOLDGREEN << "[offline] Loaded image: " << image.cols << "x" << image.rows
              << ", point count: " << cloud_input->size()
              << ", lidar_type: " << lidarTypeToString(resolved_lidar_type)
              << RESET << std::endl;

    QRDetect qr_detect(params);
    LidarDetect lidar_detect(params);

    pcl::PointCloud<pcl::PointXYZ>::Ptr qr_center_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    qr_center_cloud->reserve(4);
    qr_detect.detect_qr(image, qr_center_cloud);

    pcl::PointCloud<pcl::PointXYZ>::Ptr lidar_center_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    lidar_center_cloud->reserve(4);
    if (resolved_lidar_type == OfflineLidarType::Mech)
        lidar_detect.detect_mech_lidar(cloud_input, lidar_center_cloud);
    else
        lidar_detect.detect_solid_lidar(cloud_input, lidar_center_cloud);

    pcl::PointCloud<pcl::PointXYZ>::Ptr qr_centers(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::PointXYZ>::Ptr lidar_centers(new pcl::PointCloud<pcl::PointXYZ>);
    sortPatternCenters(qr_center_cloud, qr_centers, "camera");
    sortPatternCenters(lidar_center_cloud, lidar_centers, "lidar");

    if (qr_centers->size() != TARGET_NUM_CIRCLES || lidar_centers->size() != TARGET_NUM_CIRCLES)
    {
        std::cerr << BOLDRED
                  << "[offline] Expected 4 image centers and 4 LiDAR centers, got "
                  << qr_centers->size() << " and " << lidar_centers->size()
                  << ". Adjust ROI/target parameters and retry." << RESET << std::endl;
        return 1;
    }

    saveTargetHoleCenters(lidar_centers, qr_centers, params);

    Eigen::Matrix4f transformation;
    pcl::registration::TransformationEstimationSVD<pcl::PointXYZ, pcl::PointXYZ> svd;
    svd.estimateRigidTransformation(*lidar_centers, *qr_centers, transformation);

    pcl::PointCloud<pcl::PointXYZ>::Ptr aligned_lidar_centers(new pcl::PointCloud<pcl::PointXYZ>);
    alignPointCloud(lidar_centers, aligned_lidar_centers, transformation);
    const double rmse = computeRMSE(qr_centers, aligned_lidar_centers);

    std::cout << BOLDYELLOW << "[Result] T_lidar_to_cam =" << RESET << std::endl;
    std::cout << BOLDCYAN << std::fixed << std::setprecision(6) << transformation << RESET << std::endl;
    std::cout << BOLDYELLOW << "[Result] RMSE: " << BOLDRED << std::fixed
              << std::setprecision(4) << rmse << " m" << RESET << std::endl;

    const cv::Mat reprojection = createReprojectionImage(
        qr_detect.imageCopy_, cloud_input, lidar_centers, qr_centers,
        transformation, qr_detect.cameraMatrix_, qr_detect.distCoeffs_);

    const std::string reprojection_path = options.output_dir + "/reprojection.png";
    if (!cv::imwrite(reprojection_path, reprojection))
    {
        std::cerr << BOLDRED << "[offline] Failed to save reprojection image to "
                  << reprojection_path << RESET << std::endl;
        return 1;
    }

    if (!saveOfflineCalibration(options, params, resolved_lidar_type,
                                transformation, rmse, lidar_centers, qr_centers))
    {
        return 1;
    }

    std::cout << BOLDGREEN << "[offline] Saved reprojection image to "
              << reprojection_path << RESET << std::endl;
    std::cout << BOLDGREEN << "[offline] Saved calibration YAML to "
              << options.output_dir + "/calib_result.yaml" << RESET << std::endl;

    return 0;
}
