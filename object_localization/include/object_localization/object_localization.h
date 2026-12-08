#ifndef OBJECT_LOCALIZATION
#define OBJECT_LOCALIZATION

#include <rclcpp/rclcpp.hpp>
#include <opencv2/opencv.hpp>
#include <vector>
#include <kdl/frames.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>

/**
 * Example for transforming a pixel point to a 3D point in robot base frame
 * This code assumes centroid is at center of image and camera is located 1m above robot
 * Applied Robotics
 */
class ObjectLocalization : public rclcpp::Node
{
public:
    /**
     * constructor
     */
    ObjectLocalization();

    /**
     * Destructor
     */
    ~ObjectLocalization() = default;

    /**
     * Loads image from images/ folder, detects location 
     */
    void processImage();

private:

    /**
     * Finds the centroid location of an image in pixels
     * @param image The image to process
     * @return Object centroid location in pixels
     */
    std::vector<cv::Point2d> findCentroid(const cv::Mat & image);
    
    /**
     * Transforms contour pixel location to location in robot base frame
     * @param centroid Object centroid location in pixels
     * @return Object centroid position in robot base frame
     */
    KDL::Vector pixelToBase(const std::vector<cv::Point2d> & centroid);

    // Camera intrinsic parameters (FAKE)
    cv::Mat K_;
    cv::Mat D_;

    // height of puck in robot base frame
    double Z_b_ = 0.0254; 

    // Lab 5 results (FAKE)
    KDL::Frame T_b_c_;

    // Upper and lower HSV limits 
    cv::Scalar lower_limit_ = {100, 150, 30};
    cv::Scalar upper_limit_ = {140, 255, 255};

    // Vandy gold color https://brand.vanderbilt.edu/color/
    cv::Scalar vandy_gold_ = {72, 146, 180};

};
#endif // OBJECT_LOCALIZATION