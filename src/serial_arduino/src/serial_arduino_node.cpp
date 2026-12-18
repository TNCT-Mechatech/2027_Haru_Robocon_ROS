#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joy.hpp>

#include "SerialBridge.hpp"
#include "LinuxHardwareSerial.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <string>


//==================================================
// シリアルポート
// MEGA:
#define SERIAL_PATH_MEGA "/dev/serial/by-path/platform-fd500000.pcie-pci-0000:01:00.0-usb-0:1.4:1.0"
//"/dev/ttyACM1"

#define MAX_VALUE (255 * 0.8)
#define DPAD_VALUE (MAX_VALUE * 0.7)
#define DPAD_ACCELERATION 300.0f

//==================================================
// Raspberry Pi → MEGA
//==================================================

typedef struct
{
    uint8_t buttonA;
    uint8_t buttonB;
    uint8_t buttonX;

    uint8_t buttonCollectROT;
    uint8_t buttonCollectHand;
    uint8_t buttonCollectBack;

    uint8_t buttonCamUP;
    uint8_t buttonCamDOWN;

    uint8_t buttonRollGo;
    uint8_t buttonRollBack;

    uint8_t buttonLookUp;
    uint8_t buttonLookDown;

    int16_t joyX;
    int16_t joyY;
    int16_t joyRot;
} MEGA_t;

static_assert(sizeof(MEGA_t) == 18, "MEGA_t wire format must be 18 bytes");


//==================================================
// MEGA → Raspberry Pi
//==================================================

typedef struct
{
    uint8_t buttonA;
    uint8_t buttonB;
    uint8_t buttonX;

} Pi_t;


//==================================================
// ROS2 Node
//==================================================

class SerialArduinoNode : public rclcpp::Node
{
public:

    SerialArduinoNode()
        : Node("serial_arduino")
    {
        init_serial(SERIAL_PATH_MEGA);

        //==========================================
        // Controller 1
        //==========================================

        joy1_sub_ =
            this->create_subscription<sensor_msgs::msg::Joy>(
                "/controller/joy",
                rclcpp::SensorDataQoS(),
                std::bind(
                    &SerialArduinoNode::joy1_callback,
                    this,
                    std::placeholders::_1));


        //==========================================
        // Controller 2
        //==========================================

        joy2_sub_ =
            this->create_subscription<sensor_msgs::msg::Joy>(
                "/cont2/joy",
                rclcpp::SensorDataQoS(),
                std::bind(
                    &SerialArduinoNode::joy2_callback,
                    this,
                    std::placeholders::_1));


        //==========================================
        // 20ms周期
        //==========================================

        timer_ =
            this->create_wall_timer(
                std::chrono::milliseconds(20),
                std::bind(
                    &SerialArduinoNode::timer_callback,
                    this));


        //==========================================
        // 起動時間
        //==========================================

        start_time_ =
            std::chrono::steady_clock::now();

        last_controller1_time_ =
            start_time_;

        last_controller2_time_ =
            start_time_;

        // 未接続警告の初期時刻
        last_controller1_warning_time_ = start_time_;
        last_controller2_warning_time_ = start_time_;

        last_dpad_update_time_ = start_time_;

        RCLCPP_INFO(
            get_logger(),
            "Waiting 3 seconds before TX...");
    }


    ~SerialArduinoNode()
    {
        delete bridge2_;
        delete serial2_;
    }


private:

    //==================================================
    // シリアル
    //==================================================

    LinuxHardwareSerial *serial2_ = nullptr;

    SerialBridge *bridge2_ = nullptr;


    //==================================================
    // SerialBridge Message
    //==================================================

    sb::Message<MEGA_t> mega_msg_{};
    sb::Message<Pi_t> mega_response_msg_{};


    //==================================================
    // コントローラー入力
    //==================================================

    float dpad_current_x_ = 0.0f;
    float dpad_current_y_ = 0.0f;
    float dpad_target_x_ = 0.0f;
    float dpad_target_y_ = 0.0f;
    bool stick_control_active_ = false;
    std::chrono::steady_clock::time_point last_dpad_update_time_;



    //==================================================
    // コントローラー接続状態
    //==================================================

    bool controller1_connected_ = false;
    bool controller2_connected_ = false;


    //==================================================
    // 最後の入力受信
    //==================================================

    std::chrono::steady_clock::time_point
        last_controller1_time_;

    std::chrono::steady_clock::time_point
        last_controller2_time_;


    //==================================================
    // 未接続表示用
    //==================================================

    std::chrono::steady_clock::time_point
        last_controller1_warning_time_;

    std::chrono::steady_clock::time_point
        last_controller2_warning_time_;


    //==================================================
    // ROS
    //==================================================

    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr
        joy1_sub_;

    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr
        joy2_sub_;

    rclcpp::TimerBase::SharedPtr timer_;


    //==================================================
    // 起動時間
    //==================================================

    std::chrono::steady_clock::time_point start_time_;


    //==================================================
    // シリアル初期化
    //==================================================

    bool init_serial(const std::string &port)
    {
        //==========================================
        // MEGA
        //==========================================

        serial2_ =
            new LinuxHardwareSerial(
                port.c_str(),
                B115200);

        bridge2_ =
            new SerialBridge(serial2_);

        bridge2_->add_frame(
            0,
            &mega_msg_);

        bridge2_->add_frame(
            1,
            &mega_response_msg_);


        RCLCPP_INFO(
            get_logger(),
            "SerialBridge Connected: MEGA");

        return true;
    }

    float approach_value(float current, float target, float step)
    {
        if (current < target)
            return std::min(current + step, target);
        if (current > target)
            return std::max(current - step, target);
        return current;
    }

    void update_dpad_control(float dt)
    {
        const float step = DPAD_ACCELERATION * dt;
        dpad_current_x_ = approach_value(dpad_current_x_, dpad_target_x_, step);
        dpad_current_y_ = approach_value(dpad_current_y_, dpad_target_y_, step);
        mega_msg_.data.joyX = static_cast<int16_t>(std::round(dpad_current_x_));
        mega_msg_.data.joyY = static_cast<int16_t>(std::round(dpad_current_y_));
    }


    //==================================================
    // Controller 1
    //==================================================

    void joy1_callback(
        const sensor_msgs::msg::Joy::SharedPtr msg)
    {
        //==========================================
        // 最終受信を更新
        //==========================================

        last_controller1_time_ =
            std::chrono::steady_clock::now();


        //==========================================
        // 接続状態
        //==========================================

        if (!controller1_connected_)
        {
            controller1_connected_ = true;

            RCLCPP_INFO(
                get_logger(),
                "Controller1 Connected!");
        }


        //==========================================
        // 入力数確認
        //==========================================

        if (msg->axes.size() < 3)
            return;

        if (msg->buttons.size() < 15)
            return;

        int16_t stickX =
            static_cast<int16_t>(-msg->axes[0] * MAX_VALUE);
        int16_t stickY =
            static_cast<int16_t>(-msg->axes[1] * MAX_VALUE);
        int16_t stickRot =
            static_cast<int16_t>(-msg->axes[2] * MAX_VALUE);

        constexpr int STICK_THRESHOLD = 20;
        if (std::abs(stickX) <= STICK_THRESHOLD)
            stickX = 0;
        if (std::abs(stickY) <= STICK_THRESHOLD)
            stickY = 0;
        if (std::abs(stickRot) <= STICK_THRESHOLD)
            stickRot = 0;

        const bool dpadUp = msg->buttons[11];
        const bool dpadDown = msg->buttons[12];
        const bool dpadLeft = msg->buttons[13];
        const bool dpadRight = msg->buttons[14];

        int16_t dpadX = 0;
        int16_t dpadY = 0;
        if (dpadUp && !dpadDown)
            dpadY = DPAD_VALUE;
        else if (dpadDown && !dpadUp)
            dpadY = -DPAD_VALUE;

        if (dpadLeft && !dpadRight)
            dpadX = -DPAD_VALUE;
        else if (dpadRight && !dpadLeft)
            dpadX = DPAD_VALUE;

        const bool stickMoving =
            stickX != 0 || stickY != 0 || stickRot != 0;
        const bool dpadMoving = dpadX != 0 || dpadY != 0;

        if (stickMoving && dpadMoving)
        {
            mega_msg_.data.joyX = 0;
            mega_msg_.data.joyY = 0;
            mega_msg_.data.joyRot = 0;
            dpad_target_x_ = 0.0f;
            dpad_target_y_ = 0.0f;
            dpad_current_x_ = 0.0f;
            dpad_current_y_ = 0.0f;
            stick_control_active_ = false;
        }
        else if (stickMoving)
        {
            mega_msg_.data.joyX = stickX;
            mega_msg_.data.joyY = stickY;
            mega_msg_.data.joyRot = stickRot;
            dpad_target_x_ = 0.0f;
            dpad_target_y_ = 0.0f;
            dpad_current_x_ = 0.0f;
            dpad_current_y_ = 0.0f;
            stick_control_active_ = true;
        }
        else
        {
            dpad_target_x_ = static_cast<float>(dpadX);
            dpad_target_y_ = static_cast<float>(dpadY);
            mega_msg_.data.joyRot = 0;
            stick_control_active_ = false;
        }

        //==========================================
        // Controller 1 → MEGA
        //==========================================

        mega_msg_.data.buttonA =
            static_cast<uint8_t>(
                msg->buttons[0]);

        mega_msg_.data.buttonB =
            static_cast<uint8_t>(
                msg->buttons[1]);

        mega_msg_.data.buttonX =
            static_cast<uint8_t>(
                msg->buttons[2]);

        mega_msg_.data.buttonCollectROT =
            static_cast<uint8_t>(
                msg->buttons[5]);

        mega_msg_.data.buttonCollectHand =
            static_cast<uint8_t>(
                msg->buttons[7]);
                
        mega_msg_.data.buttonCollectBack =
            static_cast<uint8_t>(
                msg->buttons[4]);
    }


    //==================================================
    // Controller 2
    //==================================================

    void joy2_callback(
        const sensor_msgs::msg::Joy::SharedPtr msg)
    {
        //==========================================
        // 最終受信を更新
        //==========================================

        last_controller2_time_ =
            std::chrono::steady_clock::now();


        //==========================================
        // 接続状態
        //==========================================

        if (!controller2_connected_)
        {
            controller2_connected_ = true;

            RCLCPP_INFO(
                get_logger(),
                "Controller2 Connected!");
        }


        //==========================================
        // 入力数確認
        //==========================================

        if (msg->buttons.size() < 15)
            return;



        //==========================================
        // Controller 2 → MEGA
        //==========================================

        mega_msg_.data.buttonCamUP =
            static_cast<uint8_t>(
                msg->buttons[11]);

        mega_msg_.data.buttonCamDOWN =
            static_cast<uint8_t>(
                msg->buttons[12]);

        mega_msg_.data.buttonRollGo =
            static_cast<uint8_t>(
                msg->buttons[4]);

        mega_msg_.data.buttonRollBack =
            static_cast<uint8_t>(
                msg->buttons[5]);


                /*遅延が発生するため、射出角度の操作はなし
                //遅延の原因は、Controller2のスティック操作がArduino Megaに送信されるまでに時間がかかるためです。
                ///射出角度の操作はリアルタイム性が求められるため、遅延が発生すると操作感が悪くなります。
                //そのため、射出角度の操作は削除しました。
        // LT（axes[4]）：射出角度 DOWN
        mega_msg_.data.buttonLookDown =
            static_cast<uint8_t>(
                msg->axes[4] > 0.5f);

        // RT（axes[5]）：射出角度 UP
        mega_msg_.data.buttonLookUp =
            static_cast<uint8_t>(
                msg->axes[5] > 0.5f);
                */
        mega_msg_.data.buttonLookDown = 0;
        mega_msg_.data.buttonLookUp = 0;
    }


    //==================================================
    // タイマー
    //==================================================

    void timer_callback()
    {
        auto now =
            std::chrono::steady_clock::now();


        //==========================================
        // 起動後3秒待つ
        //==========================================

        auto elapsed =
            std::chrono::duration_cast<
                std::chrono::seconds>(
                    now - start_time_)
                .count();

        if (elapsed < 3)
        {
            last_dpad_update_time_ = now;
            return;
        }

        const float dt =
            std::chrono::duration<float>(
                now - last_dpad_update_time_).count();
        last_dpad_update_time_ = now;

        if (!stick_control_active_)
            update_dpad_control(dt);


        //==========================================
        // Controller 1 接続確認
        //==========================================

        auto controller1_elapsed =
            std::chrono::duration_cast<
                std::chrono::milliseconds>(
                    now - last_controller1_time_)
                .count();


        if (controller1_elapsed >= 1000)
        {
            if (controller1_connected_)
            {
                controller1_connected_ = false;
                dpad_target_x_ = 0.0f;
                dpad_target_y_ = 0.0f;
                dpad_current_x_ = 0.0f;
                dpad_current_y_ = 0.0f;
                stick_control_active_ = false;
                mega_msg_.data.joyX = 0;
                mega_msg_.data.joyY = 0;
                mega_msg_.data.joyRot = 0;

                RCLCPP_WARN(
                    get_logger(),
                    "Controller1 Disconnected!");

                last_controller1_warning_time_ =
                    now;
            }
            else
            {
                auto warning_elapsed =
                    std::chrono::duration_cast<
                        std::chrono::milliseconds>(
                            now -
                            last_controller1_warning_time_)
                        .count();

                if (warning_elapsed >= 1000)
                {
                    RCLCPP_WARN(
                        get_logger(),
                        "Controller1 is not connected.");

                    last_controller1_warning_time_ =
                        now;
                }
            }
        }


        //==========================================
        // Controller 2 接続確認
        //==========================================

        auto controller2_elapsed =
            std::chrono::duration_cast<
                std::chrono::milliseconds>(
                    now - last_controller2_time_)
                .count();


        if (controller2_elapsed >= 1000)
        {
            if (controller2_connected_)
            {
                controller2_connected_ = false;

                RCLCPP_WARN(
                    get_logger(),
                    "Controller2 Disconnected!");

                last_controller2_warning_time_ =
                    now;
            }
            else
            {
                auto warning_elapsed =
                    std::chrono::duration_cast<
                        std::chrono::milliseconds>(
                            now -
                            last_controller2_warning_time_)
                        .count();

                if (warning_elapsed >= 1000)
                {
                    RCLCPP_WARN(
                        get_logger(),
                        "Controller2 is not connected.");

                    last_controller2_warning_time_ =
                        now;
                }
            }
        }


        //==========================================
        // SerialBridge更新
        //==========================================

        bridge2_->update();


        //==========================================
        // MEGAへ送信
        //==========================================

        bridge2_->write(0);

        
    }
};


//==================================================
// main
//==================================================

int main(
    int argc,
    char **argv)
{
    rclcpp::init(
        argc,
        argv);


    rclcpp::spin(
        std::make_shared<
            SerialArduinoNode>());


    rclcpp::shutdown();

    return 0;
}
