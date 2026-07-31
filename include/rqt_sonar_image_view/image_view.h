/*
 * ROS 2 refactor of the rqt_sonar_image_view ImageView plugin.
 * Preserves rqt_gui_cpp::Plugin API, switches internals to rclcpp.
 */

#ifndef RQT_SONAR_IMAGE_VIEW__IMAGE_VIEW_H
#define RQT_SONAR_IMAGE_VIEW__IMAGE_VIEW_H

#include <memory>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rqt_gui_cpp/plugin.hpp>

#include <geometry_msgs/msg/point.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <marine_acoustic_msgs/msg/projected_sonar_image.hpp>

#include <sonar_image_proc/SonarDrawer.h>


#include <QAction>
#include <QImage>
#include <QList>
#include <QSet>
#include <QSize>
#include <QString>
#include <QWidget>

#include <opencv2/core/core.hpp>

namespace Ui { class ImageViewWidget; }

namespace rqt_sonar_image_view
{

class ImageView : public rqt_gui_cpp::Plugin
{
  Q_OBJECT

public:
  ImageView();
  ~ImageView() override;  // declare non-inline dtor

  void initPlugin(qt_gui_cpp::PluginContext & context) override;
  void shutdownPlugin() override;

  void saveSettings(qt_gui_cpp::Settings & plugin_settings,
                    qt_gui_cpp::Settings & instance_settings) const override;

  void restoreSettings(const qt_gui_cpp::Settings & plugin_settings,
                       const qt_gui_cpp::Settings & instance_settings) override;
          

protected slots:
  void updateTopicList();

protected:
  QSet<QString> getTopics(const QSet<QString> & message_types);
  void selectTopic(const QString & topic);

protected slots:
  void onTopicChanged(int index);
  void saveImage();
  void onMousePublish(bool checked);
  void onMouseLeft(int x, int y);
  void onPubTopicChanged();
  void onHideToolbarChanged(bool hide);

protected:

  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;

  // ROS 2 message callback
  void callbackImage(const marine_acoustic_msgs::msg::ProjectedSonarImage::SharedPtr msg);

  std::unique_ptr<Ui::ImageViewWidget> ui_;
  QWidget * widget_{nullptr};

  // === ROS 2 state ===
  rclcpp::Node::SharedPtr node_;  // created in initPlugin
  rclcpp::Subscription<marine_acoustic_msgs::msg::ProjectedSonarImage>::SharedPtr sub_;
  rclcpp::Publisher<geometry_msgs::msg::Point>::SharedPtr pub_mouse_left_;

  // === UI / data ===
  cv::Mat conversion_mat_;
  QString arg_topic_name;
  bool pub_topic_custom_{false};
  QAction * hide_toolbar_action_{nullptr};

  sonar_image_proc::SonarDrawer sonar_drawer_;
};

}  // namespace rqt_sonar_image_view

#endif  // RQT_SONAR_IMAGE_VIEW__IMAGE_VIEW_H
