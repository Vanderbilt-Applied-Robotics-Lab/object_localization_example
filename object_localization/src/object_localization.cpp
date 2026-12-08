#include <object_localization/object_localization.h>

ObjectLocalization::ObjectLocalization() : Node("object_localization")
{
    K_ = (cv::Mat_<double>(3, 3) <<
    1500.0, 0.0,    640.0,
    0.0,    1500.0, 360.0,
    0.0,    0.0,    1.0);

    D_ = cv::Mat::zeros(5, 1, CV_64F);

    T_b_c_ = KDL::Frame(
        KDL::Rotation::RPY(M_PI, 0, 0),
        KDL::Vector(0, 0, 1.0));
}

void ObjectLocalization::processImage()
{
    // Load image from file
    std::string package_path =
        ament_index_cpp::get_package_share_directory(
            "object_localization");

    std::string filename = package_path + "/images/Lecture19_image.png";

    cv::Mat image = cv::imread(filename);

    // Find centroid in pixels u_c, v_c
    std::vector<cv::Point2d> centroid = findCentroid(image);

    // Find centroid location in robot base frame
    KDL::Vector puck_center_in_b = pixelToBase(centroid);

    RCLCPP_INFO(this->get_logger(), "Center location in robot base frame: x = %0.4f m, y = %0.4f m, z = %0.4f m", puck_center_in_b[0], puck_center_in_b[1], Z_b_);
}

std::vector<cv::Point2d> ObjectLocalization::findCentroid(const cv::Mat & image)
{
    // convert to HSV
    cv::Mat hsv;
    cv::cvtColor(image, hsv, cv::COLOR_BGR2HSV);
    
    // Convert to a mask (black and white image where white = desired color, black = all other colors)
    cv::Mat mask;
    cv::inRange(hsv, lower_limit_, upper_limit_, mask);

    // Find Contours
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    // initialize the centroid
    std::vector<cv::Point2d> centroid = {{0,0}};

    // Check if contours were found
    if (contours.size() == 0) // No contours found
    {
        RCLCPP_INFO(this->get_logger(), "No object found");
        return centroid;
    }
    else
    {
        // Find largest contour
        int largest_index = 0;
        double max_area = 0.0;
        for (int i = 0; i < contours.size(); i++) 
        {
            double area = cv::contourArea(contours[i]);
            if (area > max_area) {
                max_area = area;
                largest_index = i;
            }
        }
        
        if (max_area < 300) // filter out small contours
        {
            RCLCPP_INFO(this->get_logger(), "No object found");
            return centroid;
        }
        else 
        {
            // Draw contours onto original image
            cv::drawContours(image, contours, largest_index, vandy_gold_, 2);

            // Find centroid of contour
            cv::Moments M = cv::moments(contours[largest_index]);

            // Prevent division by zero errors
            if (M.m00 != 0.0)
            {
                // Calculate center in pixel coordinates
                double u = M.m10 / M.m00;
                double v = M.m01 / M.m00;

                // Draw a crosshair at the puck center
                cv::drawMarker(
                    image,
                    cv::Point(cvRound(u), cvRound(v)),
                    vandy_gold_,
                    cv::MARKER_CROSS,
                    20,
                    2);
                
                centroid = {{u,v}};

                RCLCPP_INFO(this->get_logger(), "Found puck at u = %0.4f px, v = %0.4f px", u, v);
            }
        }
    }

    return centroid;
}

KDL::Vector ObjectLocalization::pixelToBase(const std::vector<cv::Point2d> & centroid)
{
    std::vector<cv::Point2d> normalized;

    cv::undistortPoints(centroid, normalized, K_, D_);

    // Calculate a
    KDL::Vector a = T_b_c_.M * KDL::Vector(
        normalized[0].x,
        normalized[0].y,
        1.0);

    // Get camera translation
    KDL::Vector t = T_b_c_.p;

    // Solve for depth in camera frame
    double Z_c = (Z_b_ - t.z()) / a.z();

    // Solve for X and Y in robot base frame
    double X_b = Z_c * a.x() + t.x();
    double Y_b = Z_c * a.y() + t.y();

    auto p_b_puck = KDL::Vector(X_b, Y_b, Z_b_);

    return p_b_puck;
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<ObjectLocalization>();

    node->processImage();

    rclcpp::shutdown();

    return 0;
}