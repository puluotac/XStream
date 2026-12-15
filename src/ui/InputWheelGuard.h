#pragma once

#include <QAbstractSpinBox>
#include <QComboBox>
#include <QEvent>
#include <QObject>
#include <QWidget>

namespace ct
{

// Install on QApplication so dynamically created fields and dialogs are covered too.
class InputWheelGuard final : public QObject
{
public:
    using QObject::QObject;

protected:
    bool eventFilter(QObject* watched, QEvent* event) override
    {
        if (event->type() == QEvent::Wheel)
        {
            for (auto* widget = qobject_cast<QWidget*>(watched); widget; widget = widget->parentWidget())
            {
                if (qobject_cast<QAbstractSpinBox*>(widget) || qobject_cast<QComboBox*>(widget))
                {
                    // Ignore rather than accept, allowing Qt to scroll the containing page.
                    event->ignore();
                    return true;
                }
                if (widget->isWindow()) break;
            }
        }
        return QObject::eventFilter(watched, event);
    }
};

} // namespace ct
