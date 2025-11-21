#include <arena_camera/polar_channel.h>

double _calculatePercentile(const cv::Mat& mat, double percentile) {
    cv::Mat flattened = mat.reshape(1, 1);
    std::vector<double> sorted;
    flattened.copyTo(sorted);
    std::sort(sorted.begin(), sorted.end());
    int index = static_cast<int>((percentile / 100.0) * (sorted.size() - 1));
    return sorted[index];
}

cv::Mat _raw_chnl_to_gray(const std::vector<cv::Mat>& img_xx) {
    int itp = cv::INTER_CUBIC;
    const cv::Mat& img_xx_r = img_xx[0];
    const cv::Mat& img_xx_g1 = img_xx[1];
    const cv::Mat& img_xx_g2 = img_xx[2];
    const cv::Mat& img_xx_b = img_xx[3];
    int h_4 = img_xx_r.rows;
    int w_4 = img_xx_r.cols;
    int h_half = h_4 * 2;
    int w_half = w_4 * 2;
    cv::Mat img_xx_r_resized, img_xx_g1_resized, img_xx_g2_resized, img_xx_b_resized;
    cv::resize(img_xx_r, img_xx_r_resized, cv::Size(w_half, h_half), 0, 0, itp);
    cv::resize(img_xx_g1, img_xx_g1_resized, cv::Size(w_half, h_half), 0, 0, itp);
    cv::resize(img_xx_g2, img_xx_g2_resized, cv::Size(w_half, h_half), 0, 0, itp);
    cv::resize(img_xx_b, img_xx_b_resized, cv::Size(w_half, h_half), 0, 0, itp);
    double k_r = 0.299, k_g = 0.587, k_b = 0.114;
    cv::Mat img_xx_gray;
    img_xx_r_resized.convertTo(img_xx_gray, CV_64F);
    img_xx_gray *= k_r;
    cv::Mat temp;
    img_xx_g1_resized.convertTo(temp, CV_64F);
    img_xx_gray += temp * k_g * 0.5;
    img_xx_g2_resized.convertTo(temp, CV_64F);
    img_xx_gray += temp * k_g * 0.5;
    img_xx_b_resized.convertTo(temp, CV_64F);
    img_xx_gray += temp * k_b * 0.5;
    return img_xx_gray;
}

cv::Mat _raw_chnl_to_rgb(const std::vector<cv::Mat>& img_xx) {
    int itp = cv::INTER_CUBIC;
    const cv::Mat& img_xx_r = img_xx[0];
    const cv::Mat& img_xx_g1 = img_xx[1];
    const cv::Mat& img_xx_g2 = img_xx[2];
    const cv::Mat& img_xx_b = img_xx[3];
    int h_4 = img_xx_r.rows;
    int w_4 = img_xx_r.cols;
    int h_half = h_4 * 2;
    int w_half = w_4 * 2;
    cv::Mat img_xx_r_resized, img_xx_g1_resized, img_xx_g2_resized, img_xx_b_resized;
    cv::resize(img_xx_r, img_xx_r_resized, cv::Size(w_half, h_half), 0, 0, itp);
    cv::resize(img_xx_g1, img_xx_g1_resized, cv::Size(w_half, h_half), 0, 0, itp);
    cv::resize(img_xx_g2, img_xx_g2_resized, cv::Size(w_half, h_half), 0, 0, itp);
    cv::resize(img_xx_b, img_xx_b_resized, cv::Size(w_half, h_half), 0, 0, itp);
    cv::Mat img_xx_rgb(h_half, w_half, CV_64FC3);
    std::vector<cv::Mat> channels(3);
    cv::split(img_xx_rgb, channels);
    img_xx_r_resized.convertTo(channels[0], CV_64F);
    img_xx_b_resized.convertTo(channels[2], CV_64F);
    cv::Mat temp_g;
    img_xx_g1_resized.convertTo(temp_g, CV_64F);
    temp_g *= 0.5;
    img_xx_g2_resized.convertTo(channels[1], CV_64F);
    channels[1] = channels[1] * 0.5 + temp_g;
    cv::merge(channels, img_xx_rgb);
    return img_xx_rgb;
}

std::vector<cv::Mat> raw2polar(const cv::Mat& img_raw) {
    // 1. split channels
    assert(img_raw.channels() == 1 && img_raw.dims == 2);   
    int new_rows = img_raw.rows / 4;
    int new_cols = img_raw.cols / 4;
    auto sample_polar_channels = [&](int row_offset1, int col_offset1, int row_offset2, int col_offset2) 
        -> std::pair<cv::Mat, cv::Mat> {
        cv::Mat r_channel(new_rows, new_cols, img_raw.type());
        cv::Mat g1_channel(new_rows, new_cols, img_raw.type());
        cv::Mat g2_channel(new_rows, new_cols, img_raw.type());
        cv::Mat b_channel(new_rows, new_cols, img_raw.type());
        for (int i = 0; i < new_rows; i++) {
            for (int j = 0; j < new_cols; j++) {
                r_channel.at<uchar>(i, j) = img_raw.at<uchar>(i * 4 + row_offset1, j * 4 + col_offset1);
                g1_channel.at<uchar>(i, j) = img_raw.at<uchar>(i * 4 + row_offset1, j * 4 + col_offset2);
                g2_channel.at<uchar>(i, j) = img_raw.at<uchar>(i * 4 + row_offset2, j * 4 + col_offset1);
                b_channel.at<uchar>(i, j) = img_raw.at<uchar>(i * 4 + row_offset2, j * 4 + col_offset2);
            }
        }
        cv::Mat gray = _raw_chnl_to_gray({r_channel, g1_channel, g2_channel, b_channel});
        cv::Mat rgb = _raw_chnl_to_rgb({r_channel, g1_channel, g2_channel, b_channel});
        return std::make_pair(gray, rgb);
    };
    auto img_90 = sample_polar_channels(0, 0, 2, 2);
    auto img_45 = sample_polar_channels(0, 1, 2, 3);
    auto img_135 = sample_polar_channels(1, 0, 3, 2);
    auto img_0 = sample_polar_channels(1, 1, 3, 3);
    cv::Mat img_90_gray = img_90.first;
    cv::Mat img_45_gray = img_45.first;
    cv::Mat img_135_gray = img_135.first;
    cv::Mat img_0_gray = img_0.first;
    cv::Mat img_90_rgb = img_90.second;
    cv::Mat img_45_rgb = img_45.second;
    cv::Mat img_135_rgb = img_135.second;
    cv::Mat img_0_rgb = img_0.second;

    // 2. Stokes vector
    cv::Mat S_0 = (img_90_gray + img_45_gray + img_135_gray + img_0_gray) / 4.0;
    cv::Mat S_1 = img_0_gray - img_90_gray;
    cv::Mat S_2 = img_45_gray - img_135_gray;
    cv::Mat S0_color = (img_90_rgb + img_45_rgb + img_135_rgb + img_0_rgb) / 4.0;
    S0_color.convertTo(S0_color, CV_8U);
    
    // 3. calc AoP
    cv::Mat denominator;
    cv::sqrt(S_1.mul(S_1) + S_2.mul(S_2) + EPSILON, denominator);
    cv::Mat sinaop = S_1 / denominator;
    cv::Mat cosaop = S_2 / denominator;
    cv::Mat aop;
    cv::phase(S_2, S_1, aop); // arctan2(S_2, S_1) to match Python
    aop *= 0.5;
    cv::Mat MASK = cv::abs(S_0) < EPSILON;
    sinaop.setTo(0.0, MASK);
    cosaop.setTo(0.0, MASK);
    
    // 4. Visualize AoP (HSV to RGB)
    cv::Mat aop_vis(S_0.rows, S_0.cols, CV_8UC3);
    for (int i = 0; i < S_0.rows; i++) {
        for (int j = 0; j < S_0.cols; j++) {
            double hue = aop.at<double>(i, j) + CV_PI / 2; // [-pi/2, pi/2] -> [0, pi]
            hue *= 180.0 / CV_PI; // [0, pi] -> [0, 180]
            aop_vis.at<cv::Vec3b>(i, j) = cv::Vec3b(
                static_cast<uchar>(hue),  // H
                180,                      // S
                255                       // V
            );
        }
    }
    cv::cvtColor(aop_vis, aop_vis, cv::COLOR_HSV2BGR);
    
    // 5. calc DoP
    cv::Mat dop;
    cv::sqrt(S_1.mul(S_1) + S_2.mul(S_2) + EPSILON, dop);
    dop /= (S_0 + EPSILON);
    dop.setTo(0.0, MASK);
    double max_dop = _calculatePercentile(dop, DOP_PERCENTILE);
    cv::min(dop, max_dop, dop);
    if (max_dop > 1) {
        dop /= max_dop;
    }
    
    // 6. Quantitize
    cv::Mat dop_img, sin_img, cos_img, S0_img;
    dop.convertTo(dop_img, CV_8U, 255.0);
    sinaop.convertTo(sin_img, CV_8U, 127.5, 127.5); // (x + 1) / 2 * 255
    cosaop.convertTo(cos_img, CV_8U, 127.5, 127.5); // (x + 1) / 2 * 255
    S_0.convertTo(S0_img, CV_8U);
    return {S0_color, S0_img, aop_vis, dop_img, sin_img, cos_img};
}

cv::Mat raw2vis(const cv::Mat& img_raw) {
    cv::Mat S0_color, S0_gray, aop_img, dop_img, sin_img, cos_img;
    std::vector<cv::Mat> res = raw2polar(img_raw);
    cv::Mat S0_color_rgb, S0_gray_rgb, dop_img_rgb;
    cv::cvtColor(res[0], S0_color_rgb, cv::COLOR_RGB2BGR);
    cv::cvtColor(res[1], S0_gray_rgb, cv::COLOR_GRAY2BGR);
    cv::cvtColor(res[3], dop_img_rgb, cv::COLOR_GRAY2BGR);
    cv::Mat top_row, bottom_row, final_image;
    cv::hconcat(S0_color_rgb, S0_gray_rgb, top_row);
    cv::hconcat(res[2], dop_img_rgb, bottom_row);
    cv::vconcat(top_row, bottom_row, final_image);
    return final_image;
}