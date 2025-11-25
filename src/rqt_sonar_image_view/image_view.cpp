#include <cmath>
#include <memory>
#include <utility>

#include <QFileDialog>
#include <QMessageBox>
#include <QPainter>
#include <QTimer>

#include <opencv2/imgproc/imgproc.hpp>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>

#include <cv_bridge/cv_bridge.hpp>
#include <sensor_msgs/image_encodings.hpp>

#include <rqt_sonar_image_view/image_view.h>

#include <sonar_image_proc/ColorMaps.h>
#include <sonar_image_proc/sonar_image_msg_interface.hpp>

#include <rclcpp/executors/single_threaded_executor.hpp>

#include <ui_image_view.h>


namespace rqt_sonar_image_view
{

using sonar_image_proc::SonarImageMsgInterface;

ImageView::ImageView()
: rqt_gui_cpp::Plugin(),
  widget_(nullptr)
{
  setObjectName("SonarImageView");
}

rqt_sonar_image_view::ImageView::~ImageView() = default;

void ImageView::initPlugin(qt_gui_cpp::PluginContext & context)
{
  // ---- UI ----
  widget_ = new QWidget();
  ui_ = std::make_unique<Ui::ImageViewWidget>();
  ui_->setupUi(widget_);

  if (context.serialNumber() > 1) {
    widget_->setWindowTitle(widget_->windowTitle() + " (" +
                            QString::number(context.serialNumber()) + ")");
  }
  context.addWidget(widget_);

  ui_->min_db_input->setValidator(new QDoubleValidator(-225, 0, 1, this));
  ui_->max_db_input->setValidator(new QDoubleValidator(-225, 0, 1, this));

  ui_->refresh_topics_push_button->setIcon(QIcon::fromTheme("view-refresh"));
  connect(ui_->refresh_topics_push_button, SIGNAL(pressed()), this, SLOT(updateTopicList()));
  connect(ui_->topics_combo_box, SIGNAL(currentIndexChanged(int)), this, SLOT(onTopicChanged(int)));

  hide_toolbar_action_ = new QAction(tr("Hide toolbar"), this);
  hide_toolbar_action_->setCheckable(true);
  ui_->image_frame->addAction(hide_toolbar_action_);
  connect(hide_toolbar_action_, SIGNAL(toggled(bool)), this, SLOT(onHideToolbarChanged(bool)));

  ui_->save_as_image_push_button->setIcon(QIcon::fromTheme("document-save-as"));
  connect(ui_->save_as_image_push_button, SIGNAL(pressed()), this, SLOT(saveImage()));

  ui_->image_frame->setOuterLayout(ui_->image_layout);

  // ---- ROS 2 node + executor ----
  node_ = std::make_shared<rclcpp::Node>("rqt_sonar_image_view");
  // Tick the executor periodically so subscriptions are serviced
  auto * timer = new QTimer(this);
  timer->setInterval(20); // ~50 Hz
  connect(timer, &QTimer::timeout, [this]() {
    if (executor_) executor_->spin_some();
  });
  timer->start();

  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);

  // Initial population of topics; honor argv[0] if provided
  updateTopicList();
  ui_->topics_combo_box->setCurrentIndex(ui_->topics_combo_box->findText(""));

  const QStringList & argv = context.argv();
  if (!argv.empty()) {
    arg_topic_name = argv[0];
    selectTopic(arg_topic_name);
  }

  pub_topic_custom_ = false;

  RCLCPP_DEBUG(node_->get_logger(), "rqt_sonar_image_view initialized");
}

void ImageView::shutdownPlugin()
{
  // Let shared_ptrs drop; executor will be torn down by Qt timer stopping on destruction
  sub_.reset();
  pub_mouse_left_.reset();
  if (executor_) {
    executor_->cancel();
    executor_.reset();
  }
  node_.reset();
}

void ImageView::saveSettings(qt_gui_cpp::Settings & /*plugin_settings*/,
                             qt_gui_cpp::Settings & instance_settings) const
{
  const QString topic = ui_->topics_combo_box->currentText();
  instance_settings.setValue("topic", topic);
  instance_settings.setValue("draw_overlay", ui_->osd_check_box->isChecked());
  instance_settings.setValue("toolbar_hidden", hide_toolbar_action_->isChecked());
}

void ImageView::restoreSettings(const qt_gui_cpp::Settings & /*plugin_settings*/,
                                const qt_gui_cpp::Settings & instance_settings)
{
  const bool draw_overlay = instance_settings.value("draw_overlay", false).toBool();
  ui_->osd_check_box->setChecked(draw_overlay);

  QString topic = instance_settings.value("topic", "").toString();
  if (!arg_topic_name.isEmpty()) {
    // keep CLI arg once
    arg_topic_name = "";
  } else {
    selectTopic(topic);
  }

  const bool toolbar_hidden = instance_settings.value("toolbar_hidden", false).toBool();
  hide_toolbar_action_->setChecked(toolbar_hidden);
}

void ImageView::updateTopicList()
{
  QSet<QString> message_types;
  // ROS 2 type name
  message_types.insert("marine_acoustic_msgs/msg/ProjectedSonarImage");

  QString selected = ui_->topics_combo_box->currentText();

  QList<QString> topics = getTopics(message_types).values();
  topics.append("");
  std::sort(topics.begin(), topics.end());
  ui_->topics_combo_box->clear();
  for (const auto & t : topics) {
    QString label(t);
    label.replace(" ", "/");
    ui_->topics_combo_box->addItem(label, QVariant(t));
  }

  selectTopic(selected);
}

QSet<QString> ImageView::getTopics(const QSet<QString> & message_types)
{
  QSet<QString> topics;

  // Query ROS 2 graph: map<topic, vector<types>>
  const auto map = node_->get_topic_names_and_types();
  for (const auto & kv : map) {
    const auto & name = kv.first;
    const auto & types = kv.second;
    for (const auto & t : types) {
      if (message_types.contains(QString::fromStdString(t))) {
        topics.insert(QString::fromStdString(name));
      }
    }
  }
  return topics;
}

void ImageView::selectTopic(const QString & topic)
{
  int index = ui_->topics_combo_box->findText(topic);
  if (index == -1) {
    QString label(topic);
    label.replace(" ", "/");
    ui_->topics_combo_box->addItem(label, QVariant(topic));
    index = ui_->topics_combo_box->findText(topic);
  }
  ui_->topics_combo_box->setCurrentIndex(index);
}

void ImageView::onTopicChanged(int index)
{
  conversion_mat_.release();
  sub_.reset();

  // reset image on topic change
  ui_->image_frame->setImage(QImage());

  const QStringList parts = ui_->topics_combo_box->itemData(index).toString().split(" ");
  const QString topic = parts.first();

  if (!topic.isEmpty()) {
    sub_ = node_->create_subscription<marine_acoustic_msgs::msg::ProjectedSonarImage>(
      topic.toStdString(),
      rclcpp::SensorDataQoS(),
      std::bind(&ImageView::callbackImage, this, std::placeholders::_1));
  }
}

void ImageView::saveImage()
{
  // take a snapshot before asking for the filename
  QImage img = ui_->image_frame->getImageCopy();

  QString file_name = QFileDialog::getSaveFileName(
      widget_, tr("Save as image"), "image.png",
      tr("Image (*.bmp *.jpg *.png *.tiff)"));

  if (file_name.isEmpty()) return;
  img.save(file_name);
}

void ImageView::onMousePublish(bool /*checked*/)
{
  // (optional) convert to rclcpp publisher if you re-enable the feature
}

void ImageView::onMouseLeft(int /*x*/, int /*y*/)
{
  // (optional) re-enable and publish via pub_mouse_left_
}

void ImageView::onPubTopicChanged()
{
  // (optional)
}

void ImageView::onHideToolbarChanged(bool hide)
{
  ui_->toolbar_widget->setVisible(!hide);
}

// ---- message callback ----
void ImageView::callbackImage(
  const marine_acoustic_msgs::msg::ProjectedSonarImage::SharedPtr msg)
{
  SonarImageMsgInterface ping(msg);

  if (ping.data_type() == sonar_image_proc::AbstractSonarInterface::TYPE_UINT32) {
    const auto min_db = ui_->min_db_input->text().toDouble();
    const auto max_db = ui_->max_db_input->text().toDouble();
    //ping.do_log_scale(min_db, max_db);

    ui_->min_db_label->show();
    ui_->min_db_input->show();
    ui_->max_db_label->show();
    ui_->max_db_input->show();
  } else {
    ui_->min_db_label->hide();
    ui_->min_db_input->hide();
    ui_->max_db_label->hide();
    ui_->max_db_input->hide();
  }

  conversion_mat_ = sonar_drawer_.drawSonar(
    ping, sonar_image_proc::InfernoColorMap(), cv::Mat(0, 0, CV_8UC3));

  QImage image(conversion_mat_.data, conversion_mat_.cols, conversion_mat_.rows,
               conversion_mat_.step[0], QImage::Format_RGB888);
  ui_->image_frame->setImage(image);
}

}  // namespace rqt_sonar_image_view

// ROS 2 pluginlib export macro (same name as ROS 1)
#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(rqt_sonar_image_view::ImageView, rqt_gui_cpp::Plugin)
