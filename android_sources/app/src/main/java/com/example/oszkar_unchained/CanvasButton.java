package com.example.oszkar_unchained;

import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.Rect;

import androidx.core.content.ContextCompat;

public class CanvasButton {

    private int buttonColor;
    private final Rect rect;

    public CanvasButton(int posX, int posY, int buttonHeight, int buttonWidth) {
        rect = new Rect(posX + buttonWidth / 2,
                posY + buttonHeight / 2,
                posX - buttonWidth / 2,
                posY - buttonHeight / 2
        );
    }

    public void setButtonColor(int color) {
        buttonColor = color;
    }

    public Rect getRect() {
        return rect;
    }

    public int getButtonColor() {
        return buttonColor;
    }

    public void draw(Canvas canvas) {

        Paint paint = new Paint();
        paint.setColor(buttonColor);

        canvas.drawRect(rect, paint);

    }

    public boolean isPressed(double x, double y) {
        if(x > rect.right && x < rect.left
           && y < rect.top && y > rect.bottom ) {

            return true;
        }
        else {
            return false;
        }

    }
}
