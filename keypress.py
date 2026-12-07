# Reads the keyboard through a pygame window
#   init() opens the window; getKey('e') returns whether that key is held down right now
#   Key names follow pygame: letters in lowercase, special keys in uppercase, e.g. 'UP', 'ESCAPE'
import pygame

def init():
    pygame.init()
    pygame.display.set_mode((400, 400))

def getKey(keyName):
    pygame.event.get()  # empty the event queue, so the window keeps responding and the key state is current
    held = pygame.key.get_pressed()[getattr(pygame, 'K_{}'.format(keyName))]
    pygame.display.update()
    return bool(held)

if __name__ == '__main__':
    init()
